#!/bin/sh
# Builds and runs the draft tests. Needs GCC 16 and the mavlink XML definitions.
#   test/run.sh <dir with common.xml> [build dir]
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
xml=${1:?usage: run.sh <message_definitions/v1.0> [build dir]}
xml=$(cd "$xml" && pwd)
build=${2:-$(mktemp -d)}
flags="-std=c++26 -freflection -Wall -Wextra -Wno-missing-field-initializers -I$here/include_v2.0 -I$here/test"

# Compile-time tests: passing means it compiles. Built as the firmware would build it.
g++ $flags -fno-exceptions -fno-rtti -c "$here/test/static_test.cpp" -o "$build/static_test.o"
echo "static tests: ok"

# Comparison with the C library generated from the same XML.
(cd "$here/../../.." && python3 -m pymavlink.tools.mavgen --lang C --wire-protocol 2.0 -o "$build/c" "$xml/common.xml" >/dev/null)
for t in interop_c parser_c; do
    g++ $flags -O2 -Wno-address-of-packed-member -isystem "$build/c" "$here/test/$t.cpp" -o "$build/$t"
    "$build/$t"
done

# The CRC: the code that runs against the code the compiler evaluates.
g++ $flags -O2 -fconstexpr-ops-limit=1000000000 "$here/test/crc_test.cpp" -o "$build/crc_test"
"$build/crc_test"

# SHA-256: the code that runs against the code the compiler evaluates. Built once as plain
# code and, if this CPU has the SHA instructions, once more using them.
g++ $flags -O2 -fconstexpr-ops-limit=1000000000 "$here/test/sha256_test.cpp" -o "$build/sha256_test"
"$build/sha256_test"
if grep -q -m1 sha_ni /proc/cpuinfo 2>/dev/null; then
  g++ $flags -O2 -msha -msse4.1 -fconstexpr-ops-limit=1000000000 "$here/test/sha256_test.cpp" -o "$build/sha256_test_ni"
  "$build/sha256_test_ni"
fi

# The router: its table against a model, and a throughput figure.
g++ $flags -O2 "$here/test/router_test.cpp" -o "$build/router_test"
"$build/router_test"

# The generator: the whole common dialect against the C library.
(cd "$here/../../.." && python3 -m pymavlink.tools.mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26" "$xml/common.xml" >/dev/null)
g++ -std=c++26 -freflection -Wall -Wextra -O2 -Wno-address-of-packed-member -I"$build/cpp26" -isystem "$build/c" \
    "$here/test/dialect_test.cpp" -o "$build/dialect_test"
"$build/dialect_test"

# Every dialect at once: the headers compile together.
(cd "$here/../../.." && python3 -m pymavlink.tools.mavgen --lang C++26 --wire-protocol 2.0 -o "$build/cpp26_all" "$xml/all.xml" >/dev/null)
g++ -std=c++26 -freflection -Wall -Wextra -I"$build/cpp26_all" -c "$here/test/all_dialects_test.cpp" -o "$build/all_dialects_test.o"
echo "all dialects: ok"

# Style: the library and tests follow .clang-format; the generated headers switch it off.
if command -v clang-format >/dev/null; then
  clang-format --dry-run -Werror "$here"/include_v2.0/mav/*.hpp "$here"/test/*.cpp "$here"/test/*.hpp
  clang-format "$build/cpp26/common.hpp" | cmp -s - "$build/cpp26/common.hpp"
  echo "clang-format: ok"
fi

# The example: it must build and run.
g++ -std=c++26 -freflection -Wall -Wextra -Wno-missing-field-initializers -O2 -I"$build/cpp26" "$here/test/example.cpp" -o "$build/example"
"$build/example" >/dev/null
echo "example: ok"

# The whole common dialect against pymavlink, both directions.
(cd "$here/../../.." && python3 -m pymavlink.tools.mavgen --lang Python3 --wire-protocol 2.0 -o "$build/py/common_dialect.py" "$xml/common.xml" >/dev/null)
g++ -std=c++26 -freflection -Wall -Wextra -O1 -I"$build/cpp26" "$here/test/interop_py.cpp" -o "$build/interop_py"
python3 "$here/test/interop_py.py" "$build/interop_py" "$build/py/common_dialect.py" 50
