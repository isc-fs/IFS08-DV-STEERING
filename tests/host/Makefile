# Host build for STEERING unit tests.
#
#   make        — build all test executables
#   make run    — build + run, exits non-zero on failure
#   make clean
#
# Stubs in stubs/ replace the STM32 HAL with type-only headers so the
# pure-logic functions in lws_sensor.c and comunicacion_direccion.c can
# be linked on x86. main.c is NOT linked (it carries int main(void) and
# the entire HAL state machine) — the math test re-declares the
# helpers from main.c, see test_steering_math.cpp.
#
# The .c sources are compiled with the C driver and the .cpp tests
# with the C++ driver, then linked together — that keeps the C
# functions in the .c files with C linkage so the `extern "C"` blocks
# in the tests find them at link time.

CC       ?= cc
CXX      ?= c++
COMMON   := -O0 -g -Wall -Wextra -Istubs -I../../Core/Inc -include stubs/main.h
CFLAGS   ?= -std=c11   $(COMMON)
CXXFLAGS ?= -std=c++17 $(COMMON)

TESTS := test_lws_parse test_can_protocol test_steering_math

all: $(TESTS)

# --- test_lws_parse: drives lwsProcessFrame ---
test_lws_parse: test_lws_parse.o lws_sensor.o
	$(CXX) $^ -o $@

test_lws_parse.o: test_lws_parse.cpp
	$(CXX) -c $(CXXFLAGS) $< -o $@

lws_sensor.o: ../../Core/Src/lws_sensor.c
	$(CC) -c $(CFLAGS) $< -o $@

# --- test_can_protocol: drives canProcessIncomingFrame ---
test_can_protocol: test_can_protocol.o comunicacion_direccion.o
	$(CXX) $^ -o $@

test_can_protocol.o: test_can_protocol.cpp
	$(CXX) -c $(CXXFLAGS) $< -o $@

comunicacion_direccion.o: ../../Core/Src/comunicacion_direccion.c
	$(CC) -c $(CFLAGS) $< -o $@

# --- test_steering_math: pure-C++ spec test, no firmware linkage ---
test_steering_math: test_steering_math.cpp
	$(CXX) $(CXXFLAGS) $^ -o $@

run: all
	@set -e ; \
	fails=0 ; \
	for t in $(TESTS) ; do \
	    echo "=== $$t ===" ; \
	    ./$$t || fails=$$((fails+1)) ; \
	done ; \
	if [ "$$fails" -ne 0 ] ; then \
	    echo "$$fails test(s) failed." ; exit 1 ; \
	else \
	    echo "All tests green." ; \
	fi

clean:
	rm -f $(TESTS) *.o
	rm -rf *.dSYM

.PHONY: all run clean
