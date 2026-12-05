# Makefile for dump1090 with ASTERIX output (Cat 021/023/247).
#
# The default target is identical to the original dump1090.
#
# Additional targets:
#   libdump1090.a  -- static library of the decoder core (for the C++ wrapper)
#   dump1090pp     -- C++ wrapper demo program (see cpp/)
#
# Build without librtlsdr (network / --ifile / ASTERIX only, no RTL device):
#   make NOHW=1

ifndef NOHW
CFLAGS?=-O2 -g -Wall -W $(shell pkg-config --cflags librtlsdr 2>/dev/null)
LDLIBS+=$(shell pkg-config --libs librtlsdr 2>/dev/null) -lpthread -lm
else
CFLAGS?=-O2 -g -Wall -W -DNO_RTLSDR
LDLIBS+=-lpthread -lm
endif
CC?=gcc
CXX?=g++
PROGNAME=dump1090

OBJS=dump1090.o anet.o asterix.o
BINOBJS=$(OBJS) dump1090_main.o

all: dump1090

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

clean:
	rm -f *.o cpp/*.o dump1090 dump1090pp libdump1090.a
