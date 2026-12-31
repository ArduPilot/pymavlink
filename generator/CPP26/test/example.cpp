// A tour of the library: two ends of a signed link, a request and its reply, a router, and
// code that builds against older and newer message definitions. Built and run by run.sh, so
// that it stays true.
#include <array>
#include <cstdio>
#include <span>

#include "common.hpp"        // generated: enums, message structs, MAVLINK_HAS_... macros
#include "mav/codec.hpp"     // encode, decode, Sender
#include "mav/features.hpp"  // questions by name
#include "mav/parser.hpp"    // Parser, Receiver
#include "mav/router.hpp"

using namespace mavlink::common;
using namespace mavlink::common::msg;

// One table for the whole dialect, built at compile time.
constexpr mav::Table table{mavlink::common::entries()};

int main() {
  std::array<std::byte, mav::max_frame_size> wire{};

  // --- The ground station: system 255, signs what it sends. ---
  mav::SigningLink gcs_key{.key = {}, .link_id = 1, .timestamp = 1000};
  mav::Sender gcs{{255, 190}, &gcs_key};

  // A message is a plain struct in XML order; enums are typed.
  PARAM_SET request{.param_value = 2.5f, .param_type = MAV_PARAM_TYPE::REAL32};
  request.param_id.set("MPC_XY_VEL_MAX");
  // Addressed without touching target_system/target_component; a system ID may be 32-bit.
  const std::size_t size = gcs.encode_to({70000, 1}, request, wire);
  std::printf("GCS sends PARAM_SET: %zu bytes, signed\n", size);

  // --- The vehicle: system 70000, shares the key. ---
  mav::SigningLink vehicle_key{.key = {}, .link_id = 2, .timestamp = 1000};
  mav::Sender vehicle{{70000, 1}, &vehicle_key};
  mav::Receiver<> from_gcs{table, &vehicle_key};

  // Bytes arrive in pieces of any size; frames inside a piece are not copied.
  const std::span<const std::byte> bytes = std::span(wire).first(size);
  for (std::span<const std::byte> piece : {bytes.first(7), bytes.subspan(7)}) {
    from_gcs.feed(piece, [&](const mav::Received& received) {
      std::printf("vehicle got message %u from %u/%u to %u/%u, crc %s, signature %s\n",
                  static_cast<unsigned>(received.frame.message_id()), received.source().system,
                  received.source().component, received.target().system, received.target().component,
                  received.crc == mav::CrcStatus::good ? "good" : "bad",
                  received.signature == mav::SignatureStatus::good ? "good" : "not good");

      PARAM_SET set;
      if (received.signature == mav::SignatureStatus::good && mav::decode(received.frame, set)) {
        std::printf("  set %.*s = %g\n", static_cast<int>(set.param_id.view().size()), set.param_id.view().data(),
                    set.param_value);

        // The reply goes back to whoever asked.
        PARAM_VALUE reply{.param_id = set.param_id,
                          .param_value = set.param_value,
                          .param_type = set.param_type,
                          .param_count = 1,
                          .param_index = 0};
        std::array<std::byte, mav::max_frame_size> out{};
        const std::size_t reply_size = vehicle.encode(reply, out);
        std::printf("  reply PARAM_VALUE: %zu bytes, signed\n", reply_size);
      }
    });
  }

  // --- A router between three links: no decoding, it reads addresses only. ---
  mav::Router<64> router{0b111};
  router.learn({70000, 1}, 2);  // the vehicle was heard on link 2
  mav::Parser parser{table};
  parser.feed(bytes, [&](const mav::Received& received) {
    std::printf("router: frame from link 0 goes to links %#x\n", router.route(received.frame, received.entry, 0));
  });
  HEARTBEAT beat{.type = MAV_TYPE::QUADROTOR, .autopilot = MAV_AUTOPILOT::FLIX, .system_status = MAV_STATE::ACTIVE};
  const std::size_t beat_size = vehicle.encode(beat, wire);
  parser.feed(std::span(wire).first(beat_size), [&](const mav::Received& received) {
    std::printf("router: broadcast from link 2 goes to links %#x\n", router.route(received.frame, received.entry, 2));
  });

  // --- Code that must build against older and newer message definitions. ---
  std::printf("TIMESYNC has target_system: %d; MAV_TYPE has SPACESHIP: %d\n", mav::has_field<TIMESYNC, "target_system">,
              mav::has_enumerator<MAV_TYPE, "SPACESHIP">);
  TIMESYNC sync{};
  mav::set<"target_system">(sync, 70000);  // compiles also where the field does not exist
#if defined(MAVLINK_HAS_TIMESYNC_target_system)
  std::printf("sync.target_system = %u\n", sync.target_system);
#endif
  std::printf("RAM: Sender %zu, Receiver<16> %zu, Parser %zu, Router<64> %zu bytes\n", sizeof(mav::Sender),
              sizeof(mav::Receiver<>), sizeof(mav::Parser), sizeof(mav::Router<64>));
}
