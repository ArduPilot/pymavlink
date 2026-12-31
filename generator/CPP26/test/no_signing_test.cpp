// The library built with MAV_NO_SIGNING, which leaves its signing code out. What does not
// sign works as before; run.sh then looks for the hash in the program. With TRY_SIGNING this
// file signs a frame and must not compile; without MAV_NO_SIGNING it must, and passes.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <span>

#include "common.hpp"
#include "mav/codec.hpp"
#include "mav/parser.hpp"
#include "mav/raw.hpp"
#include "mav/signing.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    ++failures;
    std::printf("FAILED: %s\n", what);
  }
}

constexpr mav::Table table{mavlink::common::entries()};

}  // namespace

int main() {
  namespace msg = mavlink::common::msg;
  msg::HEARTBEAT heartbeat{};
  heartbeat.type = mavlink::common::MAV_TYPE::QUADROTOR;
  heartbeat.custom_mode = 0x01020304;

  std::array<std::byte, mav::max_frame_size> one{};
  std::array<std::byte, mav::max_frame_size> two{};
  const std::size_t size = mav::encode(heartbeat, {1, 2}, 0, one);
  check(size == 10 + 9 + 2, "encode");
  mav::Sender sender{{1, 2}};
  check(sender.encode(heartbeat, two) == size && std::equal(one.begin(), one.begin() + size, two.begin()), "Sender");
  const mav::FrameView frame = *mav::FrameView::from(std::span<const std::byte>(one).first(size));
  two = {};
  check(mav::encode_raw(frame.message_id(), mav::message_info<msg::HEARTBEAT>.crc_extra, frame.payload(), {1, 2}, 0,
                        two) == size &&
            two == one,
        "encode_raw");

  // A Parser, and a Receiver that was given no key: the same frame from both.
  int parsed = 0, received = 0;
  mav::Parser parser{table};
  parser.feed(std::span<const std::byte>(one).first(size), [&](const mav::Received& found) {
    msg::HEARTBEAT back{};
    parsed += found.crc == mav::CrcStatus::good && mav::decode(found.frame, back) && back.custom_mode == 0x01020304;
  });
  mav::Receiver<0> receiver{table};
  receiver.feed(std::span<const std::byte>(one).first(size), [&](const mav::Received& found) {
    received += found.crc == mav::CrcStatus::good && found.signature == mav::SignatureStatus::not_checked;
  });
  check(parsed == 1 && received == 1, "Parser and Receiver");

#ifdef TRY_SIGNING
  mav::SigningLink link{.key = {}, .link_id = 1, .timestamp = 1000};
  check(mav::encode(heartbeat, {1, 2}, 0, two, &link) == size + mav::signature_size, "signed encode");
  mav::Receiver<2> checking{table, &link};
  int good = 0;
  checking.feed(std::span<const std::byte>(two).first(size + mav::signature_size),
                [&](const mav::Received& found) { good += found.signature == mav::SignatureStatus::good; });
  check(good == 1, "signature check");
  std::printf("with signing: %d failures\n", failures);
#else
  std::printf("without signing: %d failures\n", failures);
#endif
  return failures != 0;
}
