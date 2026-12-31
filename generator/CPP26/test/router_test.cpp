// Run-time tests of the router.
//  1. Its address table against a plain model (a std::map), under random learning, ticking
//     and look-ups. This is what exercises removal from the hash table.
//  2. A throughput figure: frames parsed, CRC-checked and routed per second, in memory.
#include "mav/router.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <utility>
#include <vector>

#include "common.hpp"
#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/parser.hpp"

namespace {

using namespace mavlink::common;
using namespace mavlink::common::msg;

struct Random {
  std::uint64_t state = 0xd1b54a32d192ed03;

  std::uint64_t next() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  }
  std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(next() % n); }
};

// What the router is specified to do, written with a map.
struct Model {
  struct Heard {
    mav::LinkMask now = 0;
    mav::LinkMask before = 0;
  };
  std::map<std::pair<mav::SystemId, mav::ComponentId>, Heard> heard;
  mav::LinkMask links;

  void learn(mav::Address a, unsigned link) {
    heard[{a.system, a.component}].now |= 1u << link;
    heard[{a.system, 0}].now |= 1u << link;
  }
  void tick() {
    for (auto it = heard.begin(); it != heard.end();) {
      it->second.before = it->second.now;
      it->second.now = 0;
      it = it->second.before == 0 ? heard.erase(it) : std::next(it);
    }
  }
  mav::LinkMask route(mav::Address target, unsigned source_link) const {
    mav::LinkMask all = links;
    if (target.system != 0) {
      auto it = target.component ? heard.find({target.system, target.component}) : heard.end();
      if (it == heard.end()) {
        it = heard.find({target.system, 0});
      }
      all = it == heard.end() ? 0 : (it->second.now | it->second.before);
    }
    return all & links & ~(1u << source_link);
  }
};

int test_table() {
  Random r;
  constexpr mav::LinkMask links = 0x3f;  // six links
  // Up to 300 records can be alive at once: 60 systems, four components each. In 512 slots
  // that makes long runs of neighbours, which is what removal has to get right.
  mav::Router<512> router{links};
  Model model{{}, links};
  std::size_t most = 0;
  int failures = 0;
  // Senders come from a small pool, so that they are heard again, age and return. System IDs
  // are spread out and collide in the low bits on purpose.
  const auto address = [&] {
    return mav::Address{(1 + r.below(30)) * (r.below(2) ? 1u : 0x10000u), static_cast<std::uint8_t>(r.below(4))};
  };
  for (int step = 0; step < 2'000'000; ++step) {
    if (r.below(300) == 0) {  // rarely, so that the table fills between ticks
      router.tick();
      model.tick();
    }
    switch (r.below(16)) {
      case 1:
      case 2:
      case 3:
      case 4:
      case 5: {
        mav::Address a = address();
        a.component = static_cast<std::uint8_t>(1 + a.component);  // a sender has a component
        const unsigned link = r.below(6);
        if (!router.learn(a, link) && ++failures <= 10) {
          std::printf("FAIL step %d: table full with %zu records\n", step, router.size());
        }
        model.learn(a, link);
        break;
      }
      default: {
        const mav::Address target = r.below(8) == 0 ? mav::Address{0, 0} : address();
        const unsigned from = r.below(6);
        if (router.route(target, from) != model.route(target, from) && ++failures <= 10) {
          std::printf("FAIL step %d: route to (%u, %u) is %#x, model says %#x\n", step,
                      static_cast<unsigned>(target.system), static_cast<unsigned>(target.component),
                      static_cast<unsigned>(router.route(target, from)),
                      static_cast<unsigned>(model.route(target, from)));
        }
        break;
      }
    }
    most = std::max(most, router.size());
    if (router.size() != model.heard.size() && ++failures <= 10) {
      std::printf("FAIL step %d: %zu records, model has %zu\n", step, router.size(), model.heard.size());
    }
  }
  std::printf("router table: 2000000 random steps against the model, up to %zu records; %d failures\n", most, failures);
  return failures;
}

void measure() {
  Random r;
  constexpr unsigned systems = 30;
  constexpr unsigned link_count = 4;
  std::vector<std::byte> stream;
  std::array<std::byte, mav::max_frame_size> frame{};
  long sent = 0;
  while (stream.size() < (32u << 20)) {
    const mav::Address from{1 + r.below(systems), static_cast<std::uint8_t>(1 + r.below(2))};
    const mav::SystemId to = 1 + r.below(systems);
    const std::uint8_t seq = static_cast<std::uint8_t>(sent);
    std::size_t n = 0;
    switch (r.below(8)) {
      case 0:
        n = mav::encode(HEARTBEAT{.type = MAV_TYPE::QUADROTOR, .custom_mode = r.below(9), .mavlink_version = 3}, from,
                        seq, frame);
        break;
      case 1:
        n = mav::encode(
            TIMESYNC{.tc1 = 1, .ts1 = static_cast<std::int64_t>(r.next()), .target_system = to, .target_component = 1},
            from, seq, frame);
        break;
      case 2: {
        PARAM_SET m{
            .target_system = to, .target_component = 1, .param_value = 1.5f, .param_type = MAV_PARAM_TYPE::REAL32};
        m.param_id.set("SOME_PARAM");
        n = mav::encode(m, from, seq, frame);
        break;
      }
      case 3: {
        STATUSTEXT m{.severity = MAV_SEVERITY::INFO};
        m.text.set("a status text of ordinary length");
        n = mav::encode(m, from, seq, frame);
        break;
      }
      default:
        n = mav::encode(ATTITUDE_QUATERNION{.time_boot_ms = static_cast<std::uint32_t>(sent),
                                            .q1 = 1,
                                            .q2 = 0.5f,
                                            .q3 = 0.25f,
                                            .q4 = 0.125f,
                                            .rollspeed = 0.1f,
                                            .pitchspeed = 0.2f,
                                            .yawspeed = 0.3f},
                        from, seq, frame);
        break;
    }
    stream.insert(stream.end(), frame.begin(), frame.begin() + n);
    ++sent;
  }

  constexpr mav::Table table{mavlink::common::entries()};
  constexpr std::size_t chunk = 4096;
  for (int pass = 0; pass < 3; ++pass) {
    mav::Parser parser{table};
    mav::Router<256> router{(1u << link_count) - 1};
    long frames = 0;
    long copies = 0;
    const auto start = std::chrono::steady_clock::now();
    for (std::size_t at = 0; at < stream.size(); at += chunk) {
      parser.feed(std::span(stream).subspan(at, std::min(chunk, stream.size() - at)),
                  [&](const mav::Received& received) {
                    const unsigned link = received.frame.system_id() % link_count;  // where this sender "is"
                    copies += std::popcount(router.route(received.frame, received.entry, link));
                    ++frames;
                  });
    }
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::printf("router throughput: %.1f M frames/s (%ld frames of %.0f bytes, %.2f links each, %.0f MB/s)\n",
                frames / seconds / 1e6, frames, double(stream.size()) / frames, double(copies) / frames,
                stream.size() / seconds / 1e6);
  }
}

}  // namespace

int main() {
  const int failures = test_table();
  measure();
  return failures != 0;
}
