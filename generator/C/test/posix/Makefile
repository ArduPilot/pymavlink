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

build: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL} test_issues test_issues_unaligned test_issues_byteswap test_diagnostics test_diagnostics_be test_diagnostics_positive test_testsuite_diagnostics

testprogs: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL}
	./testmav2.0_${TESTPROTOCOL}
	./testmav1.0_${TESTPROTOCOL}

valgrindprogs: testmav2.0_${TESTPROTOCOL} testmav1.0_${TESTPROTOCOL}
	valgrind -q ./testmav2.0_${TESTPROTOCOL}
	valgrind -q ./testmav1.0_${TESTPROTOCOL}

clean:
	rm -rf *.o *~ testmav1.0* testmav2.0* sha256_test test_issues test_issues_unaligned test_issues_byteswap test_diagnostics test_diagnostics_be test_testsuite_diagnostics

testmav1.0_${TESTPROTOCOL}: testmav.c $(COMMON)
	$(CC) $(CFLAGS) -I../../include_v1.0 -I../../include_v1.0/${TESTPROTOCOL} -o $@ testmav.c

testmav2.0_${TESTPROTOCOL}: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/${TESTPROTOCOL} -o $@ testmav.c

testmav1.0_ardupilotmega: testmav.c
	$(CC) $(CFLAGS) -I../../include_v1.0 -I../../include_v1.0/ardupilotmega -o $@ testmav.c

testmav2.0_ardupilotmega: testmav.c
	$(CC) $(CFLAGS) -I../../include_v2.0 -I../../include_v2.0/ardupilotmega -o $@ testmav.c

# the generated testsuite on the unaligned and the byte-swap (big-endian host) paths
testmav2.0_ardupilotmega_unaligned: testmav.c
	$(CC) $(CFLAGS) -DMAVLINK_ALIGNED_FIELDS=0 -I../../include_v2.0 -I../../include_v2.0/ardupilotmega -o $@ testmav.c

testmav2.0_ardupilotmega_byteswap: testmav.c
	$(CC) $(CFLAGS) -DNATIVE_BIG_ENDIAN -I../../include_v2.0 -I../../include_v2.0/ardupilotmega -o $@ testmav.c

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

# the same tests on the unaligned and the byte-swap (big-endian host) paths
test_issues_unaligned: test_issues.c
	$(CC) $(CFLAGS) -DMAVLINK_ALIGNED_FIELDS=0 -I../../include_v2.0 -I../../include_v2.0/all -o $@ test_issues.c

test_issues_byteswap: test_issues.c
	$(CC) $(CFLAGS) -DNATIVE_BIG_ENDIAN -I../../include_v2.0 -I../../include_v2.0/all -o $@ test_issues.c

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
