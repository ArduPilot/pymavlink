#!/bin/sh
# Builds and runs the tests. Needs GCC 16.2 or later (CXX names the compiler, g++ by default),
# Python and the mavlink XML definitions.
#   test/run.sh <dir with common.xml> [build dir [other definitions...]]
# Of every further directory of definitions all dialects are generated and compiled, no more:
# the tests themselves use messages of upstream MAVLink.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
xml=${1:?usage: run.sh <message_definitions/v1.0> [build dir [other definitions...]]}
xml=$(cd "$xml" && pwd)
build=${2:-$(mktemp -d)}
cxx=${CXX:-g++}
shift
[ $# -gt 0 ] && shift

# mavgen of this source tree, whatever its directory is called.
mkdir -p "$build/src"
ln -sfn "$here/../.." "$build/src/pymavlink"
mavgen() {
  (cd "$build/src" && python3 -m pymavlink.tools.mavgen "$@" >/dev/null)
}
flags="-std=c++26 -freflection -Wall -Wextra -Wno-missing-field-initializers -I$build/cpp26"

# The tests that run are built with checks: the standard library checks indices, and the
# address and undefined-behaviour sanitizers are added where their libraries are installed.
checked="-D_GLIBCXX_ASSERTIONS"
sanitize="-fsanitize=address,undefined -fno-sanitize-recover=undefined"
if echo 'int main() {}' | $cxx -x c++ $sanitize - -o "$build/sanitizer_probe" 2>/dev/null; then
  checked="$checked $sanitize"
else
  echo "the sanitizer libraries are not installed: the tests run without them"
fi

# The library under test is the generated one: the common dialect, and the same XML as C.
mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26" "$xml/common.xml"
mavgen --lang C --wire-protocol 2.0 -o "$build/c" "$xml/common.xml"

# The generator alone: which fields it takes for secrets, which dialect names it refuses.
PYTHONPATH="$build/src" python3 "$here/test/generator_checks.py" "$xml" "$@"

# Compile-time tests: passing means it compiles. Built as the firmware would build it.
$cxx $flags -fno-exceptions -fno-rtti -c "$here/test/static_test.cpp" -o "$build/static_test.o"
# And one thing that must not compile, for the reason that it names.
if ! $cxx $flags -fno-exceptions -fno-rtti -fsyntax-only -DTWO_MESSAGES_WITH_ONE_ID "$here/test/static_test.cpp" 2>&1 |
    grep -q two_messages_share_an_id_but_differ; then
  echo "FAILED: two different messages with one ID are taken into one table"
  exit 1
fi
echo "static tests: ok"

# Comparison with the C library.
for t in interop_c parser_c; do
    $cxx $flags $checked -O2 -Wno-address-of-packed-member -isystem "$build/c" "$here/test/$t.cpp" -o "$build/$t"
    "$build/$t"
done

# The CRC: the code that runs against the code the compiler evaluates.
# The CRC with its tables, which is the default, and without, which is the default at -Os;
# either can be asked for.
for options in "-O2 -DEXPECT_TABLES=1" "-Os -DEXPECT_TABLES=0" "-Os -DMAV_CRC_TABLES -DEXPECT_TABLES=1" \
               "-O2 -DMAV_CRC_NO_TABLES -DEXPECT_TABLES=0"; do
  $cxx $flags $checked $options -fconstexpr-ops-limit=1000000000 "$here/test/crc_test.cpp" -o "$build/crc_test"
  "$build/crc_test"
done

# SHA-256: the code that runs against the code the compiler evaluates. Built once as plain
# code and, if this CPU has the SHA instructions, once more using them.
$cxx $flags $checked -O2 -fconstexpr-ops-limit=1000000000 "$here/test/sha256_test.cpp" -o "$build/sha256_test"
"$build/sha256_test"
if grep -q -m1 sha_ni /proc/cpuinfo 2>/dev/null; then
  $cxx $flags $checked -O2 -msha -msse4.1 -fconstexpr-ops-limit=1000000000 "$here/test/sha256_test.cpp" -o "$build/sha256_test_ni"
  "$build/sha256_test_ni"
fi

# The router: its table against a model, and a throughput figure, which is why this one is
# built without the checks.
$cxx $flags -O2 "$here/test/router_test.cpp" -o "$build/router_test"
"$build/router_test"

# The whole common dialect against the C library.
$cxx -std=c++26 -freflection -Wall -Wextra $checked -O2 -Wno-address-of-packed-member -I"$build/cpp26" -isystem "$build/c" \
    "$here/test/dialect_test.cpp" -o "$build/dialect_test"
"$build/dialect_test"

# Every dialect at once: the headers compile together.
mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26_all" "$xml/all.xml"
$cxx -std=c++26 -freflection -Wall -Wextra -I"$build/cpp26_all" -c "$here/test/all_dialects_test.cpp" -o "$build/all_dialects_test.o"
echo "all dialects: ok"

# A message and an enum with one name: the messages have a namespace of their own.
mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26_same_name" "$here/test/same_name.xml"
$cxx -std=c++26 -freflection -Wall -Wextra -I"$build/cpp26_same_name" -fsyntax-only "$here/test/same_name_test.cpp"
echo "a message named like an enum: ok"

# What the definitions mark as deprecated, superseded or work in progress: the marks can be
# read; the compiler says nothing unless it is asked to, and then exactly where the program
# names something marked, not where the library or the generated header meets it.
mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26_marks" "$here/test/marks.xml"
marks="$cxx -std=c++26 -freflection -Wall -Wextra -I$build/cpp26_marks -fsyntax-only"
$marks -Werror -DNAME_MARKED "$here/test/marks_test.cpp"
$marks -Werror -DMAV_WARN_DEPRECATED -DMAV_WARN_SUPERSEDED -DMAV_WARN_WIP "$here/test/marks_test.cpp"
warned() {  # kind, the names that must be reported, and no others
  kind=$1
  shift
  # In the C locale: elsewhere the compiler may put other quotes around the names.
  LC_ALL=C $marks -DMAV_WARN_$kind -DNAME_MARKED "$here/test/marks_test.cpp" 2>"$build/marks_$kind.txt"
  if [ "$(grep -c 'warning:' "$build/marks_$kind.txt")" != $# ]; then
    echo "FAILED: MAV_WARN_$kind: not $# warnings"
    exit 1
  fi
  for name in "$@"; do
    if ! grep -q "$name' is deprecated" "$build/marks_$kind.txt"; then
      echo "FAILED: MAV_WARN_$kind: no warning for $name"
      exit 1
    fi
  done
}
warned DEPRECATED OLD_THING OLD_MODE NEW_MODE::OLD
warned SUPERSEDED FORMER_THING NEW_MODE::BETTER_ELSEWHERE
warned WIP DRAFT_THING DRAFT_MODE NEW_MODE::DRAFT
echo "marks of the definitions: read, and warned about only where asked and named"

n=0
for other in "$@"; do
  n=$((n + 1))
  mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26_other$n" "$other/all.xml"
  printf '#include "all.hpp"\n#include "mav/entry.hpp"\nconstexpr mav::Table table{mavlink::all::entries()};\n' |
    $cxx -std=c++26 -freflection -Wall -Wextra -I"$build/cpp26_other$n" -x c++ -fsyntax-only -
  echo "all dialects of $other: ok"
done

# Style: the library and tests follow .clang-format; the generated headers switch it off.
if command -v clang-format >/dev/null; then
  clang-format --dry-run -Werror "$here"/include_v2.0/mav/*.hpp "$here"/test/*.cpp
  clang-format "$build/cpp26/common.hpp" | cmp -s - "$build/cpp26/common.hpp"
  echo "clang-format: ok"
fi

# Without signing: MAV_NO_SIGNING leaves the code that signs and its hash out of a program,
# and code that signs then does not compile. First the same file with signing, which shows
# that the part that must not compile is refused for no other reason.
$cxx $flags $checked -O2 -DTRY_SIGNING "$here/test/no_signing_test.cpp" -o "$build/signing_test"
"$build/signing_test"
$cxx $flags $checked -O2 -DMAV_NO_SIGNING "$here/test/no_signing_test.cpp" -o "$build/no_signing_test"
"$build/no_signing_test"
if command -v nm >/dev/null; then
  if ! nm -C "$build/signing_test" | grep -q 'mav::Sha256'; then
    echo "FAILED: the hash was not found in a program that signs, so looking for it shows nothing"
    exit 1
  fi
  if nm -C "$build/no_signing_test" | grep -q 'mav::Sha256'; then
    echo "FAILED: the hash is in a program built with MAV_NO_SIGNING"
    exit 1
  fi
fi
if $cxx $flags -DMAV_NO_SIGNING -DTRY_SIGNING -fsyntax-only "$here/test/no_signing_test.cpp" 2>/dev/null; then
  echo "FAILED: code that signs compiles with MAV_NO_SIGNING"
  exit 1
fi
# Files of one program that differ in it must not link: the linker would keep the functions
# of one of them for both.
for with in "" -DMAV_NO_SIGNING; do
  echo '#include "mav/signing.hpp"' | $cxx $flags -x c++ $with -c - -o "$build/signing_code$with.o"
done
$cxx $flags -O2 -DMAV_NO_SIGNING -c "$here/test/no_signing_test.cpp" -o "$build/no_signing_test.o"
$cxx "$build/no_signing_test.o" "$build/signing_code-DMAV_NO_SIGNING.o" -o "$build/no_signing_two_files"
"$build/no_signing_two_files"
if $cxx "$build/no_signing_test.o" "$build/signing_code.o" -o "$build/signing_mixed" 2>"$build/signing_mixed.txt" ||
    ! grep -q mav_signing_code_is "$build/signing_mixed.txt"; then
  echo "FAILED: files with and without MAV_NO_SIGNING link, or fail to for another reason"
  exit 1
fi
echo "MAV_NO_SIGNING: no hash in the program, code that signs does not compile, mixed files do not link"

# The example: it must build and run.
$cxx $flags $checked -O2 "$here/test/example.cpp" -o "$build/example"
"$build/example" >/dev/null
echo "example: ok"

# The whole common dialect against pymavlink, both directions, its text forms, and signing.
mavgen --lang Python3 --wire-protocol 2.0 -o "$build/py/common_dialect.py" "$xml/common.xml"
$cxx -std=c++26 -freflection -Wall -Wextra $checked -O1 -I"$build/cpp26" "$here/test/interop_py.cpp" -o "$build/interop_py"
python3 "$here/test/interop_py.py" "$build/interop_py" "$build/py/common_dialect.py" 50

# Fuzzing harness with random inputs. A fuzzer with coverage feedback goes further: see
# test/fuzz.cpp.
$cxx -std=c++26 -freflection -Wall -Wextra -O1 -g $checked -I"$build/cpp26" "$here/test/fuzz.cpp" -o "$build/fuzz"
"$build/fuzz" --random 200000
