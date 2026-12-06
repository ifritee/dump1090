# Makefile for dump1090 with ASTERIX output (Cat 021/023/247) and an
# optional HackRF One / PortaPack input.
#
# The default target is identical to the original dump1090 (RTLSDR).
#
# Additional targets:
#   libdump1090.a  -- static library of the decoder core (for the C++ wrapper)
#   dump1090pp     -- C++ wrapper demo program (see cpp/)
#   s8tou8         -- signed->unsigned 8-bit I/Q converter (plain)
#   iq_shift       -- the same plus offset tuning: removes the HackRF DC
#                    offset spike and undoes the LO offset, for pipelines
#                    like: hackrf_transfer ... | ./iq_shift | ./dump1090 --ifile -
#
# Build without librtlsdr (no RTL receiver; --net-only / --ifile / the
# ASTERIX output and the HackRF input still work):
#   make NOHW=1
#
# The HackRF / PortaPack input (libhackrf) is added automatically when
# the libhackrf development files are found on the system; it can be
# disabled explicitly:
#   make NOHACKRF=1

CC?=gcc
CXX?=g++

ifndef NOHW
BASE_CFLAGS?=-O2 -g -Wall -W $(shell pkg-config --cflags librtlsdr 2>/dev/null)
LDLIBS+=$(shell pkg-config --libs librtlsdr 2>/dev/null) -lpthread -lm
else
BASE_CFLAGS?=-O2 -g -Wall -W -DNO_RTLSDR
LDLIBS+=-lpthread -lm
endif

# HackRF input (auto-detected, NOHACKRF=1 disables it).
HACKRF_CFLAGS := $(shell pkg-config --cflags libhackrf 2>/dev/null)
HACKRF_LIBS := $(shell pkg-config --libs libhackrf 2>/dev/null)
ifndef NOHACKRF
ifneq ($(HACKRF_LIBS),)
BASE_CFLAGS += -DHAVE_HACKRF $(HACKRF_CFLAGS)
LDLIBS += $(HACKRF_LIBS)
endif
endif

CFLAGS?=$(BASE_CFLAGS)

OBJS=dump1090.o anet.o asterix.o hackrf_rx.o
BINOBJS=$(OBJS) dump1090_main.o

all: dump1090 s8tou8 iq_shift

%.o: %.c
	$(CC) $(CFLAGS) -c $<

%.o: %.cpp
	$(CXX) $(CFLAGS) -I. -std=c++11 -c $< -o $@

dump1090: $(BINOBJS)
	$(CC) -g -o dump1090 $(BINOBJS) $(LDFLAGS) $(LDLIBS)

libdump1090.a: $(OBJS)
	ar rcs $@ $(OBJS)

dump1090pp: cpp/dump1090pp.o cpp/dump1090pp_example.o libdump1090.a
	$(CXX) -g -o dump1090pp cpp/dump1090pp.o cpp/dump1090pp_example.o libdump1090.a $(LDFLAGS) $(LDLIBS)

s8tou8: tools/s8tou8.c
	$(CC) -O2 -o s8tou8 tools/s8tou8.c

iq_shift: tools/iq_shift.c iq_dsp.h
	$(CC) -O2 -I. -o iq_shift tools/iq_shift.c -lm

clean:
	rm -f *.o cpp/*.o dump1090 dump1090pp libdump1090.a s8tou8 iq_shift
