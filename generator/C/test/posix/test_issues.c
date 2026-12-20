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
  test for issue in https://github.com/ArduPilot/pymavlink/issues/684

  MAVLink 2 trims trailing zero bytes from the payload, so a field can
  lie wholly or partly beyond msg->len. _decode() must read those bytes
  as zero on every build. The Makefile builds this file three times so
  each _decode() path is covered: test_issues (aligned, memcpy),
  test_issues_unaligned (MAVLINK_ALIGNED_FIELDS=0) and
  test_issues_byteswap (NATIVE_BIG_ENDIAN, the byte-swap path).

  Each message is checked twice:
  - straight after _encode(): finalize has written the CRC into the two
    payload bytes after msg->len, so these are not zero
  - after copying it into a buffer that has non-zero bytes past msg->len,
    as a receiver that reuses its buffer would see
*/
static unsigned issue_684_failures;

/* compare the wire-sized part: _decode() does not write struct padding */
static void issue_684_check(const char *name, const mavlink_message_t *msg,
                            const void *expected, const void *decoded, uint8_t max_len)
{
    const uint8_t *e = (const uint8_t *)expected;
    const uint8_t *d = (const uint8_t *)decoded;
    const bool ok = memcmp(e, d, max_len) == 0;
    printf("  %-46s len=%2u/%2u %s\n", name, (unsigned)msg->len, (unsigned)max_len, ok ? "OK" : "FAIL");
    if (ok) {
        return;
    }
    for (uint8_t i = 0; i < max_len; i++) {
        if (e[i] != d[i]) {
            printf("    struct byte %2u: expected 0x%02x got 0x%02x\n", (unsigned)i, (unsigned)e[i], (unsigned)d[i]);
        }
    }
    issue_684_failures++;
}

#define ISSUE_684_CHECK(label, name_lower, NAME_UPPER, expected) do {                   \
        mavlink_message_t msg, stale;                                                   \
        mavlink_##name_lower##_t decoded;                                               \
        mavlink_msg_##name_lower##_encode(1, 1, &msg, &(expected));                     \
        memset(&decoded, 0x5A, sizeof(decoded));                                        \
        mavlink_msg_##name_lower##_decode(&msg, &decoded);                              \
        issue_684_check(label " after encode", &msg, &(expected), &decoded,             \
                        MAVLINK_MSG_ID_##NAME_UPPER##_LEN);                             \
        stale = msg;                                                                    \
        memset(_MAV_PAYLOAD_NON_CONST(&stale) + stale.len, 0xA5,                        \
               sizeof(stale.payload64) - stale.len);                                    \
        memset(&decoded, 0x5A, sizeof(decoded));                                        \
        mavlink_msg_##name_lower##_decode(&stale, &decoded);                            \
        issue_684_check(label " stale buffer", &stale, &(expected), &decoded,           \
                        MAVLINK_MSG_ID_##NAME_UPPER##_LEN);                             \
    } while (0)

static void test_issue_684(void)
{
    printf("Testing issue 684 (MAVLINK_NEED_BYTE_SWAP=%d MAVLINK_ALIGNED_FIELDS=%d)\n",
           (int)MAVLINK_NEED_BYTE_SWAP, (int)MAVLINK_ALIGNED_FIELDS);

    // trimmed target_component: the byte after msg->len holds the CRC
    mavlink_command_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.command = MAV_CMD_DO_SET_MODE;
    ack.result = MAV_RESULT_ACCEPTED;
    ack.target_system = 42;
    ISSUE_684_CHECK("COMMAND_ACK target_component", command_ack, COMMAND_ACK, ack);

    // partly trimmed int32 (same wire bytes in either byte order)
    memset(&ack, 0, sizeof(ack));
    ack.command = MAV_CMD_DO_SET_MODE;
    ack.result_param2 = 0x00123400;
    ISSUE_684_CHECK("COMMAND_ACK partial result_param2", command_ack, COMMAND_ACK, ack);

    // whole extension trimmed, as in the original report
    mavlink_hil_gps_t gps;
    memset(&gps, 0, sizeof(gps));
    gps.time_usec = 1234567890123ULL;
    gps.lat = 473977418;
    gps.lon = 85455939;
    gps.alt = 488000;
    gps.eph = gps.epv = gps.vel = gps.cog = UINT16_MAX;
    gps.fix_type = 3;
    gps.satellites_visible = 10;
    ISSUE_684_CHECK("HIL_GPS id+yaw", hil_gps, HIL_GPS, gps);

    // partly trimmed uint16: one of these two trims in each byte order
    gps.yaw = 0x0001;
    ISSUE_684_CHECK("HIL_GPS partial yaw 0x0001", hil_gps, HIL_GPS, gps);
    gps.yaw = 0x0100;
    ISSUE_684_CHECK("HIL_GPS partial yaw 0x0100", hil_gps, HIL_GPS, gps);

    // float array: element 1 partly trimmed, elements 2 and 3 trimmed
    mavlink_attitude_quaternion_t att;
    const uint32_t partial_float_bits = 0x00ABCD00;
    memset(&att, 0, sizeof(att));
    att.time_boot_ms = 1000;
    att.q1 = 1.0f;
    att.rollspeed = 0.5f;
    att.repr_offset_q[0] = 1.0f;
    memcpy(&att.repr_offset_q[1], &partial_float_bits, sizeof(partial_float_bits));
    ISSUE_684_CHECK("ATTITUDE_QUATERNION repr_offset_q", attitude_quaternion, ATTITUDE_QUATERNION, att);

    // char array partly trimmed
    mavlink_statustext_t text;
    memset(&text, 0, sizeof(text));
    text.severity = MAV_SEVERITY_INFO;
    memcpy(text.text, "hi", 2);
    ISSUE_684_CHECK("STATUSTEXT text", statustext, STATUSTEXT, text);

    if (issue_684_failures > 0) {
        printf("Issue684: %u trimmed decode(s) returned wrong values\n", issue_684_failures);
        exit(1);
    }
}

int main(int argc, const char *argv[])
{
    test_issue_1019();
    test_issue_684();

    return 0;
}

