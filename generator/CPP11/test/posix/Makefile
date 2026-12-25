
CXX ?= g++
CXXFLAGS ?= -std=c++11 -g -O0 -Wall -pthread
GENDIR ?= ../../include_v2.0
GTESTTAR := .deps/gtest-1.12.1.tar.gz
GTESTURL := https://github.com/google/googletest/archive/refs/tags/release-1.12.1.tar.gz
GTESTROOT ?= $(CURDIR)/.deps/googletest-release-1.12.1
GTESTINC ?= -I$(GTESTROOT)/googletest/include -I$(GTESTROOT)/googletest
GTESTSRC ?= $(GTESTROOT)/googletest/src/gtest-all.cc
MSGDEFDIR ?= ../../../../../message_definitions/v1.0

# a dialect is a directory with a mavlink.h; an included file without
# messages, such as wip_deprecated_superseded_base, gets none
DIALECTS := $(notdir $(patsubst %/mavlink.h,%,$(wildcard $(GENDIR)/*/mavlink.h)))
TARGETS := $(foreach d,$(DIALECTS),mavtest_$(d))

all: run_tests test_diagnostics test_diagnostics_positive test_gtestsuite_diagnostics test_gtestsuite_diagnostics_skipwip

$(GTESTTAR):
	mkdir -p $(dir $@)
	curl -L -C - -o $@ $(GTESTURL)

deps: $(GTESTTAR)
	tar -xf $(GTESTTAR) -C .deps

gtest-all.o: $(GTESTSRC)
	$(CXX) $(CXXFLAGS) $(GTESTINC) -I"$(dir $(GTESTSRC))../" -c -o $@ $<

mavtest_%: mtest.cpp gtest-all.o $(foreach d,$(DIALECTS),$(GENDIR)/$(d)/$(d).hpp)
	$(CXX) $(CXXFLAGS) $(GTESTINC) -I $(GENDIR)/$* -o $@ $< gtest-all.o

run_tests: deps $(TARGETS)
	for f in $(TARGETS); do \
		./$$f; \
	done

# Regression test: with every diagnostic macro opted-in, the generated
# headers must not warn about their own generated code (see
# test_diagnostics.cpp). Uses -Werror regardless of the CXXFLAGS override
# above, since a silently-reintroduced misplaced attribute should fail CI.
test_diagnostics: test_diagnostics.cpp $(GENDIR)/all/all.hpp
	$(CXX) $(CXXFLAGS) -Wextra -Werror -I $(GENDIR)/all -o $@ $<
	./$@

# Positive counterpart: proves the diagnostics actually fire on real use of
# a flagged message struct or enum entry, using the dedicated
# tests/wip_deprecated_superseded.xml fixture. Expected to FAIL to build -
# see check_diagnostics_fire.sh.
# Fixture dialect used by the positive test; generated on demand so a plain
# `make` works without test_generator.sh having run first, and regenerated
# when the fixture XML or the generator changes.
$(GENDIR)/wip_deprecated_superseded/wip_deprecated_superseded.hpp: ../../../../tests/wip_deprecated_superseded.xml ../../../../tests/wip_deprecated_superseded_base.xml ../../../../tools/mavgen.py $(wildcard ../../../*.py)
	../../../../tools/mavgen.py --lang C++11 -o $(GENDIR) --wire-protocol=2.0 $<

.PHONY: test_diagnostics_positive
test_diagnostics_positive: test_diagnostics_positive.cpp check_diagnostics_fire.sh $(GENDIR)/wip_deprecated_superseded/wip_deprecated_superseded.hpp
	./check_diagnostics_fire.sh $(CXX) $(CXXFLAGS) -Wextra -Werror -I $(GENDIR)/wip_deprecated_superseded

# Pins the generated gtestsuite.hpp fix history against a real dialect
# with the opt-in macros actually defined and run, in both the
# deprecated() (no skip needed) and unavailable()-plus-skip
# configurations documented in message.hpp - see the two .cpp files for
# what each one is guarding against. Deliberately no -Wextra (unlike
# test_diagnostics above): this compiles real struct field access via
# mtest.cpp against a full dialect, and -Wextra's -Wunused-parameter
# would flag mtest.cpp's own pre-existing, unrelated
# mavlink_get_msg_entry() stub. -Wno-address-of-packed-member suppresses
# the other pre-existing, unrelated noise from that same real field
# access; the per-message diagnostics this test actually cares about are
# plain -Wdeprecated-declarations/-Wattributes, covered by -Wall.
# run_gtest_count.sh checks each runs the number of tests the header defines.
# The skip test uses the wip_deprecated_superseded fixture rather than
# common: it needs at least one WIP message, and common's WIP messages
# change as they are promoted upstream.
test_gtestsuite_diagnostics: test_gtestsuite_diagnostics.cpp gtest-all.o $(GENDIR)/common/common.hpp run_gtest_count.sh
	$(CXX) $(CXXFLAGS) -Werror -Wno-address-of-packed-member -I $(GENDIR)/common -o $@ test_gtestsuite_diagnostics.cpp gtest-all.o
	./run_gtest_count.sh $(GENDIR)/common/gtestsuite.hpp all $@

test_gtestsuite_diagnostics_skipwip: test_gtestsuite_diagnostics_skipwip.cpp gtest-all.o $(GENDIR)/wip_deprecated_superseded/wip_deprecated_superseded.hpp run_gtest_count.sh
	$(CXX) $(CXXFLAGS) -Werror -Wno-address-of-packed-member -I $(GENDIR)/wip_deprecated_superseded -o $@ test_gtestsuite_diagnostics_skipwip.cpp gtest-all.o
	./run_gtest_count.sh $(GENDIR)/wip_deprecated_superseded/gtestsuite.hpp skipwip $@

clean:
	rm -f gtest-all.o $(TARGETS) test_diagnostics test_gtestsuite_diagnostics test_gtestsuite_diagnostics_skipwip

gen: $(wildcard $(MSGDEFDIR)/*.xml)
	mkdir -p $(GENDIR)
	for d in $^; do	\
		../../../../tools/mavgen.py -o $(GENDIR) --wire-protocol 2.0 --lang C $$d;	\
		../../../../tools/mavgen.py -o $(GENDIR) --wire-protocol 2.0 --lang C++11 $$d;	\
	done
