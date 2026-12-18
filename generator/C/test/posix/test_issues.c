/*
  test specific issues
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <assert.h>
#include <stddef.h>
#include <stdbool.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#define MAVLINK_USE_CONVENIENCE_FUNCTIONS
#define MAVLINK_USE_MESSAGE_INFO
#define MAVLINK_COMM_NUM_BUFFERS 2

// this trick allows us to make mavlink_message_t as small as possible
// for this dialect, which saves some memory
#include <version.h>
#define MAVLINK_MAX_PAYLOAD_LEN MAVLINK_MAX_DIALECT_PAYLOAD_SIZE

#include <mavlink_types.h>
static mavlink_system_t mavlink_system = {42,11,};

#define MAVLINK_ASSERT(x) assert(x)
static void comm_send_ch(mavlink_channel_t chan, uint8_t c) {}

#include <mavlink.h>

/*
  test for issue in https://github.com/ArduPilot/pymavlink/issues/1019
 */
static void test_issue_1019(void)
{
    uint8_t TestBuffer[]={/* 0xFD,0x1C, */ 0x00,0x00,0xFD,0x01,0x01,0x1E,0x00,0x00,0xE5,0x87,0x10,0x00,0x7c,0xdd,0x8c,0xba,0xfb,0xa6,0xa6,0xba,0x74,0x5a,0xdc,0xbc,0x98,0x97,0x99,0xb9};
    uint32_t msg_count = 0;
    mavlink_message_t last_msg, rmsg;
    mavlink_status_t status, rstatus;

    printf("Testing issue 1019\n");

    memset(&status, 0, sizeof(status));
    memset(&last_msg, 0, sizeof(last_msg));

    for (uint8_t i=0; i<sizeof(TestBuffer); i++) {
        uint8_t c = TestBuffer[i];
        uint8_t res = mavlink_frame_char_buffer(&last_msg, &status, c, &rmsg, &rstatus);
        if (res == 1) {
            printf("Got message %u\n", (unsigned)rmsg.msgid);
            msg_count++;
        }
    }
    // we should not have received a message
    if (msg_count > 0) {
        printf("Issue1019: incorrectly received corrupt message\n");
        exit(1);
    }
}

/*
  mavlink_msg_to_send_buffer() must reproduce a received frame as it arrived.

  A MAVLink 2 frame may carry payload bytes the sender did not trim; the frame
  checksum covers every payload byte on the wire. mavlink_msg_to_send_buffer()
  used to trim the payload again and rewrite the length byte while keeping the
  received checksum, so relaying such a frame produced a packet that the next
  hop rejected as a bad CRC.
 */
static void test_relay_untrimmed_payload(void)
{
    /* HEARTBEAT (msgid 0, 9 byte payload) whose trailing payload bytes are
       zero, as sent by a peer that does not trim */
    static const uint8_t payload[9] = { 6, 0, 0, 0, 0, 0, 0, 0, 0 };
    uint8_t frame[MAVLINK_MAX_PACKET_LEN];
    uint8_t out[MAVLINK_MAX_PACKET_LEN];
    uint16_t frame_len = 0, out_len;
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(MAVLINK_MSG_ID_HEARTBEAT);
    mavlink_message_t msg, rmsg;
    mavlink_status_t status, rstatus;
    uint16_t checksum;
    uint8_t res;

    printf("Testing relay of an untrimmed frame\n");

    if (entry == NULL) {
        printf("Relay: HEARTBEAT missing from the message table\n");
        exit(1);
    }

    frame[frame_len++] = MAVLINK_STX;
    frame[frame_len++] = sizeof(payload);
    frame[frame_len++] = 0;      /* incompat_flags */
    frame[frame_len++] = 0;      /* compat_flags */
    frame[frame_len++] = 7;      /* seq */
    frame[frame_len++] = 1;      /* sysid */
    frame[frame_len++] = 1;      /* compid */
    frame[frame_len++] = MAVLINK_MSG_ID_HEARTBEAT & 0xFF;
    frame[frame_len++] = (MAVLINK_MSG_ID_HEARTBEAT >> 8) & 0xFF;
    frame[frame_len++] = (MAVLINK_MSG_ID_HEARTBEAT >> 16) & 0xFF;
    memcpy(&frame[frame_len], payload, sizeof(payload));
    frame_len += sizeof(payload);
    checksum = crc_calculate(&frame[1], MAVLINK_NUM_HEADER_BYTES - 1);
    crc_accumulate_buffer(&checksum, (const char *)payload, sizeof(payload));
    crc_accumulate(entry->crc_extra, &checksum);
    frame[frame_len++] = (uint8_t)(checksum & 0xFF);
    frame[frame_len++] = (uint8_t)(checksum >> 8);

    /* the frame we would relay has to be valid in the first place */
    memset(&status, 0, sizeof(status));
    memset(&msg, 0, sizeof(msg));
    res = 0;
    for (uint16_t i = 0; i < frame_len; i++) {
        uint8_t r = mavlink_frame_char_buffer(&msg, &status, frame[i], &rmsg, &rstatus);
        if (r != MAVLINK_FRAMING_INCOMPLETE) {
            res = r;
        }
    }
    if (res != MAVLINK_FRAMING_OK) {
        printf("Relay: received frame did not parse (%u)\n", res);
        exit(1);
    }

    /* relaying it must give the frame back byte for byte */
    out_len = mavlink_msg_to_send_buffer(out, &rmsg);
    if (out_len != frame_len || memcmp(out, frame, frame_len) != 0) {
        printf("Relay: relayed frame is not the frame we received\n");
        exit(1);
    }

    /* and the next hop must accept it */
    memset(&status, 0, sizeof(status));
    memset(&msg, 0, sizeof(msg));
    res = 0;
    for (uint16_t i = 0; i < out_len; i++) {
        uint8_t r = mavlink_frame_char_buffer(&msg, &status, out[i], &rmsg, &rstatus);
        if (r != MAVLINK_FRAMING_INCOMPLETE) {
            res = r;
        }
    }
    if (res != MAVLINK_FRAMING_OK) {
        printf("Relay: relayed frame rejected by the next hop (%u)\n", res);
        exit(1);
    }
}


int main(int argc, const char *argv[])
{
    test_issue_1019();
    test_relay_untrimmed_payload();

    return 0;
}
