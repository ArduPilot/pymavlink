# C++26 MAVLink 2 library

A MAVLink 2 library for C++26 and its pymavlink generator target (`--lang C++26`).
The generator writes plain structs with annotations; one generic library, which reads the
annotations by reflection, does the encoding, decoding, parsing, signing and routing.

Status: a working draft. It needs GCC 16.2 or later (`-std=c++26 -freflection`); no other
compiler implements what it uses yet. MAVLink 1 frames are read and written too, for links
to radios and programs that speak nothing else.

## Quick start

Generate a dialect and the library headers next to it:

```sh
python3 -m pymavlink.tools.mavgen --lang C++26 --wire-protocol 2.0 -o out message_definitions/v1.0/common.xml
```

```cpp
#include "common.hpp"     // generated
#include "mav/codec.hpp"
#include "mav/parser.hpp"

using namespace mavlink::common;       // the enums
using namespace mavlink::common::msg;  // the messages

constexpr mav::Table table{mavlink::common::entries()};  // built at compile time

// Sending. We are system 1, component 1.
mav::Sender link{{1, 1}};
std::array<std::byte, mav::max_frame_size> out;
HEARTBEAT beat{};
beat.type = MAV_TYPE::QUADROTOR;
beat.autopilot = MAV_AUTOPILOT::FLIX;
std::size_t size = link.encode(beat, out);

// Receiving. Bytes come in pieces of any size.
mav::Parser parser{table};
parser.feed(bytes_read, [&](const mav::Received& received) {
  COMMAND_LONG command;
  if (mav::decode(received.frame, command)) {
    // ...
  }
});
```

`test/example.cpp` is a longer tour: a signed request to a 32-bit system ID, the reply,
routing, and code that builds against older and newer message definitions. It is built and
run by the tests.

Build with `g++ -std=c++26 -freflection -I out`. The library is header-only, does not
allocate, does not throw and builds with `-fno-exceptions -fno-rtti`.

## What the generator writes

For each dialect `<name>`:

- `<name>.hpp`: the enums in `namespace mavlink::<name>` and the message structs in
  `mavlink::<name>::msg`, with using-declarations for everything the included dialects
  define, so user code names a message through the dialect it builds against and does not
  break when a message moves between dialects.
- `<name>_features.hpp`: a macro `MAVLINK_HAS_<MESSAGE>` and `MAVLINK_HAS_<MESSAGE>_<field>`
  for each message and field.
- `shared_enums.hpp`, only if an enum is extended by several dialects (see below).
- `mav/`: a copy of the library headers.

A message is an aggregate in the field order of the XML:

```cpp
/// Time synchronization message. ...
struct [[=mav::message{.id = 111, .crc_extra = 34, .min_len = 16, .max_len = 18}]] TIMESYNC {
  /// Time sync timestamp 1. Syncing: 0. Responding: Timestamp of responding component.
  /// Units: ns.
  [[=mav::wire{0}]] std::int64_t tc1;

  /// Time sync timestamp 2. Timestamp of syncing component (mirrored in response).
  /// Units: ns.
  [[=mav::wire{8}]] std::int64_t ts1;

  /// Target system id. Request: 0 (broadcast) or id of specific system. ...
  [[=mav::wire{16}, =mav::extension, =mav::target_system]] mav::SystemId target_system;

  /// Target component id. ...
  [[=mav::wire{17}, =mav::extension, =mav::target_component]] mav::ComponentId target_component;
};
```

## The library

| Header | What it has |
| --- | --- |
| `mav/codec.hpp` | `encode`, `encode_to`, `decode`, `Sender` (sending side of a link); `encode_v1`, `encode_to_v1` for MAVLink 1 |
| `mav/parser.hpp` | `Parser`, `Receiver` (parser plus signature check) |
| `mav/router.hpp` | `Router`: which links a frame goes to |
| `mav/signing.hpp` | `SigningLink`, `SigningStreams`: MAVLink 2 signing |
| `mav/address.hpp` | `target`, `set_target`, `source_of`, `target_of` |
| `mav/features.hpp` | `has_message`, `has_field`, `set<"name">`, `get_or<"name">`, ... |
| `mav/param.hpp` | parameter values in the float of `PARAM_VALUE` / `PARAM_SET` |
| `mav/raw.hpp` | `encode_raw`, `encode_raw_v1`: a frame from payload bytes; `split_frame`, `join_frame`: a frame as its parts and back |
| `mav/sequence.hpp` | `SequenceTracker`: frames lost and out of order, per sender, from the sequence numbers |
| `mav/visit.hpp` | `visit`: decode a frame whose message type is known only at run time |
| `mav/text.hpp` | optional: `to_json`, `to_yaml`, `enumerator_name`, `message_name`, for logs |
| `mav/frame.hpp` | `FrameView`: a frame as its bytes, header fields read on demand |
| `mav/entry.hpp` | `Entry`, `Table`: what is known about a message without its type |
| `mav/types.hpp` | `SystemId`, `ComponentId`, `MessageId`, `Address`, `chars<N>` |
| `mav/annotations.hpp`, `mav/reflect.hpp` | the annotations and how they are read; `marks_of`: deprecated, superseded, work in progress |
| `mav/crc.hpp`, `mav/sha256.hpp` | the checksum and the hash |
| `mav/check.hpp` | tests only: recomputes layout and `CRC_EXTRA` from a struct |

The declarations carry documentation comments; Doxygen 1.18 reads the headers.

## Why it is built this way

**Data from the generator, code from the compiler.** The C and C++11 targets generate a
serializer per message. Here the generator writes only what the XML says, as structs and
annotations, and the encoder is one loop over a struct's fields that the compiler expands
per message. The generated headers are data that can be read and reviewed; the logic exists
once and is tested once.

**Messages in a namespace of their own.** `mavlink::common::msg::HEARTBEAT`, as the C++11
generator has it, so code written for that names its messages the same way, and a message
and an enum may have one name. The library still takes the dialect:
`mav::dialect_messages<^^mavlink::common>` looks into its `msg`.

**Structs in XML order, layout in annotations.** On the wire, fields are sorted by size and
extensions follow in XML order, so a struct cannot mirror the wire without packing and
surprises. The struct therefore keeps the order of the documentation, and each field's wire
offset is an annotation. The generator already knows offsets, lengths and `CRC_EXTRA`, so it
writes them down; computing them by reflection in every build would cost compile time for
nothing. A test (`mav/check.hpp`) recomputes them by reflection and compares, so a generator
bug cannot hide.

**Typed fields.** A field that takes its values from an enum has that enum as its type, and
the enum has the field's size as its underlying type, when all fields that use the enum
agree on it (189 of 195 enum fields in `common`). Enumerators drop the enum's prefix:
`MAV_TYPE::QUADROTOR`. A message ID is its own type, `mav::MessageId`, so that it cannot be
passed where a system ID is expected.

**32-bit system IDs without a sentinel in user code.** With `MAVLINK_IFLAG_SYSID32` and
`MAVLINK_IFLAG_TARGET32`, a source or target above 255 travels in an extended header and the
payload byte holds 255. As the struct is not the wire image, a target system field is simply
32 bits wide; encode and decode move it to and from the header as needed. Code that only
wants to address a message uses `mav::Address`, `mav::target(msg)`, `mav::set_target()` and
`sender.encode_to(address, msg, out)`, which find the fields by annotation: a few messages
name them differently.

**`char[N]` fields have two setters.** A string shorter than N is NUL-terminated on the wire
and one of exactly N characters is not; some fields are documented as always terminated,
and the XML does not say which. `chars<N>::set()` fills all N, `set_z()` keeps a terminator,
and the caller picks.

**No I/O, no threads, no policy.** The library turns messages into bytes and bytes into
messages. It reads and writes buffers the caller owns and keeps per-link state in objects
the caller owns (`Sender`, `Parser` or `Receiver`, `SigningLink`), so it fits a bare-metal
loop as well as an asynchronous framework, and two links never share hidden state.

**Two layers.** The frame layer (`FrameView`, `Table`, `Parser`, `Router`, signing) knows a
message only as an `Entry`: ID, `CRC_EXTRA`, lengths and where the target fields are. A
router works on this layer alone and never instantiates a message type. The typed layer
(`encode`, `decode`) is paid for per message that is actually used.

**The parser reports, the caller decides.** A frame is delivered with what was found: known
or unknown message, CRC good or bad or not checkable, and with `Receiver` the result of the
signature check. Whether to drop a frame with a bad signature, or to forward a message the
table does not know, is for the application: a router and a flight controller answer
differently. By default only frames with a good CRC are delivered, and after noise the
search goes on from the next byte, so a real frame inside a false one is not lost. A frame
that lies whole in the caller's buffer is not copied.

**A frame that is not delivered is not searched either.** The CRC of an unknown message
cannot be checked, and its payload may be a file or a tunnelled byte stream that somebody
else wrote. If it were searched like noise, a frame written into that payload would be
delivered under the name of whoever carried it. So such a frame is passed over whole when
the start of the next frame follows it, or the end of the data at `flush()`; only when
something else follows is it taken for noise and searched. A frame of a known message
that fails its check is judged the same way when it comes right after another frame: one
wrong bit in a frame must not be enough to have its payload searched. After noise, what
looks like a frame and fails its check is taken for more noise and searched. In the test
with heavy noise, where every fourth noise byte is a start byte, the two rules cost 4.0 %
of the undamaged frames, the first alone 3.6 %. With MAVLink 2 alone the first cost
0.7 %, against 12 % for passing over every such frame blindly, as the C parser does: the
start of a MAVLink 1 frame has no flags byte that would give a false one away.
Searching costs a CRC over every false frame, at worst a whole frame's work for each byte
of noise, so the parser counts the bytes it checks in vain against those it delivers and
stops searching while there are too many: a frame that fails its check is then passed
over whole, as the C parser does. In the same test this costs another 0.05 % of the
frames, and no stream costs more than a few times the work of clean frames.
A parser that is out of step, after noise or a late start, can still find a frame inside
a payload, like any MAVLink parser: against that only signing helps.

**MAVLink 1 is a second form of frame, not a second library.** The parser finds both forms
in one stream and `frame.version()` tells them apart; all else is the same for both: the
table, `decode`, the router, the sequence numbers. `ParserOptions::mavlink1` switches the
reading off for a link that has no use for it. A `Sender` is told which form its link
speaks and can be switched; when to switch, for example once the other side was heard to
speak MAVLink 2, is the caller's rule. A MAVLink 1 frame carries the message without its
extension fields, as the C library sends it, and they read as zero; pymavlink sends them
all the same, and that is understood too. What MAVLink 1 cannot say is not sent, and
nothing is cut to fit: `encode_v1()` returns 0 for a message ID or a system ID above 255.
MAVLink 1 frames cannot be signed, so a `Receiver` with a key reports each of them as
unsigned, and a link that accepts only signed frames drops them by the rule it has anyway.

**Signing needs two things from the caller.** The timestamp of every link with a key must
follow a clock, also on a link that only receives: it is what makes a recorded frame old.
And links that share a key should share one `SigningStreams`, given to each `Receiver`;
on their own they would each accept the same frame once. When the memory of senders is
full, a new sender takes the place of one that was silent for over a minute.

**Deprecated, superseded, work in progress.** The definitions mark messages, enums and
entries so. The generated headers keep the marks as annotations
(`mav::deprecated{"2020-06", "MISSION_ITEM_INT"}`, `mav::superseded{...}`, `mav::wip`), and
`mav::marks_of(^^msg::MISSION_ITEM)` reads them at compile time, with the date and the
replacement. The compiler says nothing about them by default, so that new definitions do
not break a build that treats warnings as errors. `-DMAV_WARN_DEPRECATED`,
`-DMAV_WARN_SUPERSEDED` and `-DMAV_WARN_WIP` make each kind `[[deprecated]]`: the compiler
then warns where the program names something marked, and not where the library or code
that goes through a dialect by reflection meets it.

**Signing can be left out.** A program that encodes carries the code that signs and SHA-256
with it, also if it never signs: about 1.1 KB on a Cortex-M. `-DMAV_NO_SIGNING`, given to
every file of the program alike, leaves them out; files that differ in it do not link. `SigningLink` is then a type without a
definition, so code that signs or checks a signature does not compile, and nothing is sent
unsigned by mistake.

**The router reads addresses only.** `Router::route()` returns a bit mask of links for a
frame; it does not decode, copy or send. It learns where systems are from the frames it is
given and forgets them when the caller's `tick()` says they have been silent; when its
table is full it learns nobody new until then, and `refused()` counts that. Any number
of senders may share a link, and one system may be heard on several. Rules about which
links may talk to each other are the caller's: a mask applied to the answer. The static
tests build the router of mavros that way, with its FCU, GCS and UAS links.

**Two ways to ask what exists.** Code that must build against older and newer definitions
needs to know at compile time whether a message, field or enumerator is there.
`mav::has_field<M, "name">`, `mav::set<"name">(msg, value)` and the like answer by name and
compile either way; they cover fields and enumerators. They cannot help code that names a
missing type, so the generator also writes `MAVLINK_HAS_...` macros for `#if`.

**Enums that several dialects extend are defined once.** `ardupilotmega` and others add
entries to `MAV_CMD` of `common`, and not every dialect that does so includes `common`.
A C++ enum cannot be extended later, and defining it per dialect behind include guards
would make its content depend on include order. Such an enum is defined once, with all
entries, in `mavlink::shared`, and each dialect names it with a using-declaration.

**Everything is `constexpr`.** Encoding, decoding, parsing, signing and routing run in
constant expressions, so most tests are `static_assert`s: a wrong byte fails the build.
The code that runs may differ from the code the compiler evaluates in three places (plain
`memcpy` for scalars, the CRC tables, the SHA instructions), and each of these is compared
with its compile-time twin by a test.

**Frames without structs.** A bridge that carries messages in a form of its own has payload
bytes, or a frame already taken apart, and no message type. `mav::encode_raw()` makes a
frame from a payload the way `encode()` does; `mav::split_frame()` and `mav::join_frame()`
turn a frame into its parts and back without computing anything, so the checksum and the
signature of a forwarded frame stay as they were.

**Text for logs is optional and written by reflection.** `mav/text.hpp` writes any message
as JSON (one line) or YAML (one list item), with enums and flags by name. Nothing else
includes it. With `mav::visit` a logger handles every message of a dialect in three lines:

```cpp
mav::visit<^^mavlink::common>(received.frame, [&](const auto& msg) {
  mav::to_json(msg, [&](std::string_view piece) { log.write(piece); });
});
```

This is the one place where the cost is per message of the dialect and not per message
used: `visit` instantiates its function for all of them.

Keys and passwords stay out of the text. The XML does not say which fields those are, so
the generator has a short list of field names (`secret_key`, `key`, `passkey`, `password`,
`pin`, `puk` and the like) and marks them `[[=mav::secret]]`; the writers put `"<secret>"`
in their place unless `TextOptions::secrets` is set.

**Speed where it is free.** The CRC is computed eight bytes at a time with tables, 4 KiB of
constant data. A build that optimises for size (`-Os`) does without them and adds byte by
byte, as the C library does: on a microcontroller the tables would be a third of the code.
`-DMAV_CRC_TABLES` and `-DMAV_CRC_NO_TABLES` choose whatever the optimisation. SHA-256 uses the x86 SHA or ARMv8 SHA2
instructions when the build enables them (`-msha -msse4.1`, `+sha2`); there is no run-time
detection, and `-DMAV_SHA256_PORTABLE` keeps them out.

## Tests

`test/run.sh <message_definitions/v1.0> [build dir [other definitions...]]` builds and
runs everything. It needs GCC 16.2 or later (`CXX` names the compiler), Python and the XML
files of upstream MAVLink (`mavlink/mavlink`): the tests use the 32-bit target of
`TIMESYNC`, which ArduPilot's copy does not have yet. Of further directories of
definitions every dialect is generated and compiled. The tests that run are built with the
index checks of the standard library (`_GLIBCXX_ASSERTIONS`) and, if the libraries are
present, with the address and undefined-behaviour sanitizers; only the router test, which
measures throughput, is not. clang-format and PyYAML are used if present. The `cpp26-tests` job of
`.github/workflows/test.yml` runs it on Ubuntu 26.10 with `g++-16`, with ArduPilot's
definitions as the further ones.

| Test | What it shows |
| --- | --- |
| `static_test.cpp` | compile-time: round trips, exact bytes of known frames, truncation, wide IDs, signing rules, parser, router, raw frames, sequence numbers, MAVLink 1, text, annotations against reflection; with a switch, two different messages with one ID, which must not compile |
| `interop_c.cpp` | random messages against the generated C library: same bytes as MAVLink 2 and as MAVLink 1, each side parses the other; signed frames; parameter union |
| `parser_c.cpp` | random noisy streams of MAVLink 2 and MAVLink 1 frames: every undamaged frame is found unless something that is passed over whole covers it, compared with a reference scan and the C parser; clean streams: no frame is found inside the payload of an unknown message |
| `generator_checks.py` | every array field whose name hints at a secret is marked `mav::secret` or was reviewed; dialect names that cannot be namespaces are refused |
| `dialect_test.cpp` | every message of `common` against the C library, 200 random payloads each, and 200 more as MAVLink 1 for the 142 messages it can carry |
| `interop_py.cpp`, `interop_py.py` | every message of `common` against pymavlink, both directions, also as MAVLink 1; its JSON against the values sent and its YAML against the JSON; signing: the same bytes from both signers, and the same verdict from both receivers on frames signed by either side: new ones, ones with an old timestamp, accepted ones sent again byte for byte, first frames up to and over a minute late, damaged, wrongly keyed and unsigned ones |
| `fuzz.cpp` | streams of both forms of frame built from arbitrary bytes: the frames found do not depend on how the stream is cut, every byte is accounted for, every message decodes, encodes back and writes as clean text |
| `all_dialects_test.cpp` | all dialects of `all.xml` compile together |
| `same_name_test.cpp`, `same_name.xml` | a message and an enum with one name |
| `marks_test.cpp`, `marks.xml` | deprecated, superseded and work in progress: the marks are read; no warning by default, and with `MAV_WARN_...` one for each marked thing the program names; a replacement named at more length than is kept; entries named like their enum |
| `router_test.cpp` | the router's table against a model; prints a throughput figure |
| `no_signing_test.cpp` | built with `MAV_NO_SIGNING`: encoding and parsing work, the hash is not in the program, code that signs does not compile, a file built without it does not link with one built with it |
| `crc_test.cpp`, `sha256_test.cpp` | the code that runs against the code the compiler evaluates and against known values |
| `example.cpp` | the example builds and runs |

## Measured

On a Ryzen 7 9700X, GCC 16.2, `-O2`, one core:

- Parsing, CRC check and routing of frames in memory: 22 million frames per second.
  No sockets and no copying to output links are in this figure.
- Encoding an `ATTITUDE_QUATERNION`: 24 ns; decoding it: 6 ns. Signing adds about 300 ns
  with the portable hash and about 105 ns with the SHA instructions.
- Reading MAVLink 1 as well costs nothing on frames (2 GB of frames per second either
  way). Bytes that are no frame are passed over at 7 GB/s; with MAVLink 2 alone, where one
  start byte is looked for, at 200 GB/s.
- Sizes on x86-64: `Sender` 24 bytes, `Parser` 336, `Receiver<16>` 632, `Receiver<0>` 384
  (senders remembered elsewhere), `Router<64>` 1304. On a 32-bit ARM: 16, 324, 608, 352
  and 1292.
- Including the generated `common.hpp` takes 0.45 s; building the table of all 390 messages
  of `all.xml` takes 2.6 s.
- Text: JSON for two messages is 8 KiB of code at `-Os`; for all 235 messages of `common`
  through `mav::visit`, 300 KiB including their decoders and name tables.

The tests against the C library, the parser, router, CRC and SHA-256 tests, the fuzz
harness with 20000 random inputs and the example run on an emulated Cortex-M4F
(QEMU `mps2-an386`) and on an emulated T-Head C906 (QEMU `virt`), bare metal, without
failures; the compile-time tests pass for both. Of the router test, the throughput part
needs 32 MiB and so ran only on the C906. The CRC and SHA-256 tests also pass on AArch64
under QEMU. A big-endian build compiles; it has never run.

## Not done

- Clang: it has no annotations yet. clang-format 23 handles the library but pulls
  annotations apart, so generated headers switch it off.
- C++ modules.
- Fuzzing with coverage feedback as a routine. `test/fuzz.cpp` has the entry point fuzzers
  call; the test script and CI run it with random inputs under the address and
  undefined-behaviour sanitizers. AFL++ 5.03c, built from source with its GCC plugin, has
  run it once, for four minutes: 138593 runs, no crash, no hang. libFuzzer needs Clang.
- A run on real hardware. The microcontroller runs above are on emulators, built with a
  GCC 16.2 compiled for the purpose: no distribution has an `arm-none-eabi` or
  `riscv64-unknown-elf` GCC 16 yet.
- Helpers for further sub-protocols; `mav/param.hpp` is the only one.
- Messages that use `char[N]` for raw bytes (`PARAM_EXT_SET.param_value`) get `chars<N>`
  like text.
- Names are those of the XML, and some are macros elsewhere: the enumerators `ERROR`,
  `NO_ERROR` and `DEBUG`, the fields `min` and `max`. `windows.h` and `-DDEBUG` break them.
- The `<ENUM>_ENUM_END` entries of the C library are not generated: they are not values of
  the enum, and reflection can list an enum's entries where a count is needed.
