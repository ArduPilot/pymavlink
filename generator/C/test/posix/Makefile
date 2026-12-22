# We really don't want -Wno-address-of-packed-member here, as it's hiding potential 
# errors in the generator, but without it, we can't run the tests to completion. 
# particular issues are with pointers to arrays right now. TODO - fix the generator and remove this.
CFLAGS = -g -Wall -Werror -O0 -Wno-address-of-packed-member -Wno-unused-function
TESTPROTOCOL = ardupilotmega
ALLPROTOCOLS = minimal test common ardupilotmega

all:
	for p in ${ALLPROTOCOLS}; do make -f Makefile build TESTPROTOCOL=$$p; done

test:
	for p in ${ALLPROTOCOLS}; do make -f Makefile testprogs TESTPROTOCOL=$$p || exit 1; done

valgrindtest:
	for p in ${ALLPROTOCOLS}; do make -f Makefile valgrindprogs TESTPROTOCOL=$$p || exit 1; done

build: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL} test_issues test_diagnostics test_diagnostics_be test_diagnostics_positive test_testsuite_diagnostics

testprogs: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL}
	./testmav2.0_${TESTPROTOCOL}
	./testmav1.0_${TESTPROTOCOL}

valgrindprogs: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL}
	valgrind -q ./testmav2.0_${TESTPROTOCOL}
	valgrind -q ./testmav1.0_${TESTPROTOCOL}

clean:
	rm -rf *.o *~ testmav1.0* testmav2.0* sha256_test test_issues test_diagnostics test_diagnostics_be test_testsuite_diagnostics test_cpp_string_cxx11 test_cpp_string_cxx17 test_cpp_string_sep test_cpp_string_neg_ptr.log test_cpp_string_neg_len.log test_cpp_string_neg_dst.log test_cpp_string_neg_c.log test_cpp_string_neg_cxx98.log

testmav1.0_${TESTPROTOCOL}: testmav.c $(COMMON)
	$(CC) $(CFLAGS) -I../../include_v1.0 -I../../include_v1.0/${TESTPROTOCOL} -o $@ testmav.c

testmav2.0_${TESTPROTOCOL}: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/${TESTPROTOCOL} -o $@ testmav.c

testmav1.0_ardupilotmega: testmav.c
	$(CC) $(CFLAGS) -I../../include_v1.0 -I../../include_v1.0/ardupilotmega -o $@ testmav.c

testmav2.0_ardupilotmega: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/ardupilotmega -o $@ testmav.c

testmav1.0_common: testmav.c
	$(CC) $(CFLAGS) -I../../include_v1.0 -I../../include_v1.0/common -o $@ testmav.c

testmav2.0_common: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/common -o $@ testmav.c

testmav2.0_minimal: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/minimal -o $@ testmav.c

sha256_test: sha256_test.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -o $@ sha256_test.c

parse_tlog: parse_tlog.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/ardupilotmega -o $@ parse_tlog.c

test_issues: test_issues.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/all -o $@ test_issues.c

test_diagnostics: test_diagnostics.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/all -o $@ test_diagnostics.c

test_diagnostics_be: test_diagnostics_be.c
	$(CC) $(CFLAGS) -DNATIVE_BIG_ENDIAN -I../../include_v2.0 -I../../include_v2.0/all -o $@ test_diagnostics_be.c

# Fixture dialect used by the positive tests; generated on demand so a plain
# `make` works without test_generator.sh having run first, and regenerated
# when the fixture XML or the generator changes.
../../include_v2.0/wip_deprecated_superseded/mavlink.h: ../../../../tests/wip_deprecated_superseded.xml ../../../../tests/wip_deprecated_superseded_base.xml ../../../../tools/mavgen.py $(wildcard ../../../*.py)
	../../../../tools/mavgen.py --lang C -o ../../include_v2.0 --wire-protocol=2.0 $<

.PHONY: test_diagnostics_positive
test_diagnostics_positive: test_diagnostics_positive.c check_diagnostics_fire.sh ../../include_v2.0/wip_deprecated_superseded/mavlink.h
	./check_diagnostics_fire.sh $(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/wip_deprecated_superseded

# the generated testsuite.h, built and run with every diagnostic macro
# opted in (see test_testsuite_diagnostics.c)
test_testsuite_diagnostics: test_testsuite_diagnostics.c testmav.c ../../include_v2.0/wip_deprecated_superseded/mavlink.h
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/wip_deprecated_superseded -o $@ test_testsuite_diagnostics.c
	./$@

# the C++ string field helpers in mavlink_cpp_string.h, built as C++11 and
# C++17, and with the copy compiled once (MAVLINK_STRING_SEPARATE);
# -Wvla checks MAVLINK_STRING never declares a variable-length array.
# Passing a pointer where a field is expected (to mavlink_string_copy and
# to MAVLINK_STRING_LEN), an array destination too small for the field,
# and including the header from C or from C++98 must each fail to compile
# with the header's own diagnostic rather than some unrelated error
# (matching only the wording gcc and clang share: clang omits the argument
# list g++ prints).
CPP_STRING_FLAGS = $(CFLAGS) -Wextra -Wvla -I../../include_v2.0 -I../../include_v2.0/common

.PHONY: test_cpp_string
test_cpp_string: test_cpp_string.cpp test_cpp_string_sep.cpp
	$(CXX) $(CPP_STRING_FLAGS) -std=c++11 -o $@_cxx11 test_cpp_string.cpp
	./$@_cxx11
	$(CXX) $(CPP_STRING_FLAGS) -std=c++17 -O2 -o $@_cxx17 test_cpp_string.cpp
	./$@_cxx17
	$(CXX) $(CPP_STRING_FLAGS) -std=c++11 -DMAVLINK_STRING_SEPARATE -o $@_sep test_cpp_string.cpp test_cpp_string_sep.cpp
	./$@_sep
	! LC_ALL=C $(CXX) $(CPP_STRING_FLAGS) -std=c++11 -DTEST_STRING_POINTER_MUST_FAIL -c -o /dev/null test_cpp_string.cpp > $@_neg_ptr.log 2>&1
	grep -q "no matching function for call to 'mavlink_string_copy" $@_neg_ptr.log
	! LC_ALL=C $(CXX) $(CPP_STRING_FLAGS) -std=c++11 -DTEST_STRING_LEN_POINTER_MUST_FAIL -c -o /dev/null test_cpp_string.cpp > $@_neg_len.log 2>&1
	grep -q "no matching function for call to '_mav_string_len" $@_neg_len.log
	! LC_ALL=C $(CXX) $(CPP_STRING_FLAGS) -std=c++11 -DTEST_STRING_DST_MUST_FAIL -c -o /dev/null test_cpp_string.cpp > $@_neg_dst.log 2>&1
	grep -q "destination must hold the field plus a NUL" $@_neg_dst.log
	! echo '#include <mavlink_cpp_string.h>' | LC_ALL=C $(CC) $(CPP_STRING_FLAGS) -x c -c -o /dev/null - > $@_neg_c.log 2>&1
	grep -q "mavlink_cpp_string.h is C++ only" $@_neg_c.log
	! echo '#include <mavlink_cpp_string.h>' | LC_ALL=C $(CXX) $(CPP_STRING_FLAGS) -x c++ -std=c++98 -c -o /dev/null - > $@_neg_cxx98.log 2>&1
	grep -q "mavlink_cpp_string.h needs C++11 or later" $@_neg_cxx98.log
