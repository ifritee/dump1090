/* dump1090.h -- shared definitions of dump1090.
 *
 * This header was extracted from dump1090.c as part of the ASTERIX fork
 * (see asterix.c) so that the ASTERIX output module and the C++ wrapper
 * (src/cpp/dump1090pp.*) can access the decoder state.  The structures are
 * exactly the ones dump1090.c uses internally.
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *  *  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  *  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef DUMP1090_H
#define DUMP1090_H

#include <stdint.h>
#include <time.h>
#include <pthread.h>
#include "anet.h"

/* When NO_RTLSDR is defined (CMake -DNOHW=ON, or the automatic fallback
 * when librtlsdr is not found) the program is built without
 * librtlsdr.  It still fully supports --net-only, --ifile and every
 * network/ASTERIX feature; it simply cannot open a local RTLSDR device. */
#ifdef NO_RTLSDR
typedef void rtlsdr_dev_t;     /* Dummy type for no-hardware builds. */
#else
#include "rtl-sdr.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MODES_DEFAULT_RATE         2000000
#define MODES_DEFAULT_FREQ         1090000000
#define MODES_DEFAULT_WIDTH        1000
#define MODES_DEFAULT_HEIGHT       700
#define MODES_ASYNC_BUF_NUMBER     12
#define MODES_DATA_LEN             (16*16384)   /* 256k */
#define MODES_AUTO_GAIN            -100         /* Use automatic gain. */
#define MODES_MAX_GAIN             999999       /* Use max available gain. */

#define MODES_PREAMBLE_US 8       /* microseconds */
#define MODES_LONG_MSG_BITS 112
#define MODES_SHORT_MSG_BITS 56
#define MODES_FULL_LEN (MODES_PREAMBLE_US+MODES_LONG_MSG_BITS)
#define MODES_LONG_MSG_BYTES (112/8)
#define MODES_SHORT_MSG_BYTES (56/8)

#define MODES_ICAO_CACHE_LEN 1024 /* Power of two required. */
#define MODES_ICAO_CACHE_TTL 60   /* Time to live of cached addresses. */
#define MODES_UNIT_FEET 0
#define MODES_UNIT_METERS 1

/* Receiver type (Modes.device_type / Modes.device_used); see the
 * --device-type option and modesInitInput() in dump1090.c.
 * HackRF / PortaPack input: hackrf_rx.c (built with -DHAVE_HACKRF). */
#define MODES_DEVICE_AUTO   0   /* RTLSDR first, then HackRF. */
#define MODES_DEVICE_RTLSDR 1
#define MODES_DEVICE_HACKRF 2

#define MODES_MAX_BITERRORS 2     /* Maximum correctable bit errors. */
/* Number of entries in error syndrome table:
 * Single bit errors: 107 (bits 5-111)
 * Two-bit errors: 107*106/2 = 5671
 * Total: 5778 */
#define NERRORINFO 5778

#define MODES_DEBUG_DEMOD (1<<0)
#define MODES_DEBUG_DEMODERR (1<<1)
#define MODES_DEBUG_BADCRC (1<<2)
#define MODES_DEBUG_GOODCRC (1<<3)
#define MODES_DEBUG_NOPREAMBLE (1<<4)
#define MODES_DEBUG_NET (1<<5)
#define MODES_DEBUG_JS (1<<6)
#define MODES_DEBUG_ASTERIX (1<<7)

/* When debug is set to MODES_DEBUG_NOPREAMBLE, the first sample must be
 * at least greater than a given level for us to dump the signal. */
#define MODES_DEBUG_NOPREAMBLE_LEVEL 25

#define MODES_INTERACTIVE_REFRESH_TIME 250      /* Milliseconds */
#define MODES_INTERACTIVE_ROWS 15               /* Rows on screen */
#define MODES_INTERACTIVE_TTL 60               /* TTL before being removed */

#define MODES_NET_MAX_FD 1024
#define MODES_NET_OUTPUT_SBS_PORT 30003
#define MODES_NET_OUTPUT_RAW_PORT 30002
#define MODES_NET_INPUT_RAW_PORT 30001
#define MODES_NET_HTTP_PORT 8080
#define MODES_CLIENT_BUF_SIZE 1024
#define MODES_NET_SNDBUF_SIZE (1024*64)

#define MODES_NOTUSED(V) ((void) V)

/* Structure used to describe a networking client. */
struct client {
    int fd;         /* File descriptor. */
    int service;    /* TCP port the client is connected to. */
    char buf[MODES_CLIENT_BUF_SIZE+1];    /* Read buffer. */
    int buflen;                         /* Amount of data on buffer. */
};

/* Structure used to describe an aircraft in iteractive mode. */
struct aircraft {
    uint32_t addr;      /* ICAO address */
    char hexaddr[7];    /* Printable ICAO address */
    char flight[9];     /* Flight number */
    int altitude;       /* Altitude */
    int speed;          /* Velocity computed from EW and NS components. */
    int track;          /* Angle of flight. */
    time_t seen;        /* Time at which the last packet was received. */
    long messages;      /* Number of Mode S messages received. */
    /* Encoded latitude and longitude as extracted by odd and even
     * CPR encoded messages. */
    int odd_cprlat;
    int odd_cprlon;
    int even_cprlat;
    int even_cprlon;
    double lat, lon;    /* Coordinated obtained from CPR encoded data. */
    long long odd_cprtime, even_cprtime;
    struct aircraft *next; /* Next aircraft in our linked list. */
};

/* Program global state. */
struct modesState {
    /* Internal state */
    pthread_t reader_thread;
    pthread_mutex_t data_mutex;     /* Mutex to synchronize buffer access. */
    pthread_cond_t data_cond;       /* Conditional variable associated. */
    unsigned char *data;            /* Raw IQ samples buffer */
    uint16_t *magnitude;            /* Magnitude vector */
    uint32_t data_len;              /* Buffer length. */
    int fd;                         /* --ifile option file descriptor. */
    int data_ready;                 /* Data ready to be processed. */
    uint32_t *icao_cache;           /* Recently seen ICAO addresses cache. */
    uint16_t *maglut;               /* I/Q -> Magnitude lookup table. */
    int exit;                       /* Exit from the main loop when true. */

    /* RTLSDR */
    int dev_index;
    int gain;
    int enable_agc;
    rtlsdr_dev_t *dev;
    int freq;
    int ppm_error;

    /* Receiver selection and HackRF options (see hackrf_rx.c).
     * device_type selects the receiver (default MODES_DEVICE_AUTO);
     * device_used is set by modesInitInput() to what actually opened. */
    int device_type;
    int device_used;
    int hackrf_lna_gain;           /* --hackrf-lna, dB (default 32). */
    int hackrf_vga_gain;           /* --hackrf-vga, dB (default 30). */
    int hackrf_amp;                /* --hackrf-amp: ~11 dB RF amp. */
    int hackrf_freq_offset;        /* --hackrf-offset, Hz (default 500000):
                                      * LO offset tuning against the HackRF
                                      * DC offset spike -- the signal is
                                      * shifted back digitally (iq_dsp.h);
                                      * 0 tunes the LO on the signal. */

    /* Networking */
    char aneterr[ANET_ERR_LEN];
    struct client *clients[MODES_NET_MAX_FD]; /* Our clients. */
    int maxfd;                      /* Greatest fd currently active. */
    int sbsos;                      /* SBS output listening socket. */
    int ros;                        /* Raw output listening socket. */
    int ris;                        /* Raw input listening socket. */
    int https;                      /* HTTP listening socket. */

    /* Configuration */
    char *filename;                 /* Input form file, --ifile option. */
    int loop;                       /* Read input file again and again. */
    int fix_errors;                 /* Single bit error correction if true. */
    int check_crc;                  /* Only display messages with good CRC. */
    int raw;                        /* Raw output format. */
    int debug;                      /* Debugging mode. */
    int net;                        /* Enable networking. */
    int net_only;                   /* Enable just networking. */
    int interactive;                /* Interactive mode */
    int interactive_rows;           /* Interactive mode: max number of rows. */
    int interactive_ttl;            /* Interactive mode: TTL before deletion. */
    int stats;                      /* Print stats at exit in --ifile mode. */
    int onlyaddr;                   /* Print only ICAO addresses. */
    int metric;                     /* Use metric units. */
    int aggressive;                 /* Aggressive detection algorithm. */
    int quiet;                      /* Suppress the startup messages. */

    /* ASTERIX output configuration (implemented in asterix.c) */
    char *asterix_out;              /* --asterix-out <host:port>, NULL = off */
    int asterix_sac;                /* System Area Code. */
    int asterix_sic;                /* System Identification Code. */
    int asterix_cat23_interval;     /* Cat 023 heartbeat period, sec (0=off) */
    int asterix_cat247_interval;    /* Cat 247 announce period, sec (0=off) */
    int asterix_ttl;                /* Multicast TTL (multicast targets). */

    /* Interactive mode */
    struct aircraft *aircrafts;
    long long interactive_last_update;  /* Last screen update in milliseconds */

    /* Statistics */
    long long stat_valid_preamble;
    long long stat_demodulated;
    long long stat_goodcrc;
    long long stat_badcrc;
    long long stat_fixed;
    long long stat_single_bit_fix;
    long long stat_two_bits_fix;
    long long stat_http_requests;
    long long stat_sbs_connections;
    long long stat_out_of_phase;

    /* Reference location for surface position decoding.
     *
     * CPR (Compact Position Reporting) for surface positions works differently
     * than airborne positions: it uses a smaller coordinate range and requires
     * a reference position to resolve ambiguity. Instead of asking users to
     * configure their location, we automatically compute it by averaging all
     * successfully decoded airborne positions. Since surface decoding only
     * requires the reference to be within 45 nautical miles, even a rough
     * average of overflying aircraft positions works well. */
    double ref_lat, ref_lon;    /* Reference latitude and longitude. */
    int ref_count;              /* Number of positions used in the average. */
};

/* The single global program state.  Note: this makes the library
 * non-reentrant -- only one decoder instance can run per process. */
extern struct modesState Modes;

/* The struct we use to store information about a decoded message. */
struct modesMessage {
    /* Generic fields */
    unsigned char msg[MODES_LONG_MSG_BYTES]; /* Binary message. */
    int msgbits;                /* Number of bits in message */
    int msgtype;                /* Downlink format # */
    int crcok;                  /* True if CRC was valid */
    uint32_t crc;               /* Message CRC */
    int errorbit;               /* Bit corrected. -1 if no bit corrected. */
    int aa1, aa2, aa3;          /* ICAO Address bytes 1 2 and 3 */
    int phase_corrected;        /* True if phase correction was applied. */
    long long timestamp;        /* Reception time, ms since the epoch. */

    /* DF 11 */
    int ca;                     /* Responder capabilities. */
    int iid;                    /* Interrogator Identifier (IID). */

    /* DF 17, 18 */
    int metype;                 /* Extended squitter message type. */
    int mesub;                  /* Extended squitter message subtype. */
    int heading_is_valid;
    int heading;
    int aircraft_type;
    int fflag;                  /* 1 = Odd, 0 = Even CPR message. */
    int tflag;                  /* UTC synchronized? */
    int raw_latitude;           /* Non decoded latitude */
    int raw_longitude;          /* Non decoded longitude */
    char flight[9];             /* 8 chars flight number. */
    int ew_dir;                 /* 0 = East, 1 = West. */
    int ew_velocity;            /* E/W velocity. */
    int ns_dir;                 /* 0 = North, 1 = South. */
    int ns_velocity;            /* N/S velocity. */
    int vert_rate_source;       /* Vertical rate source. */
    int vert_rate_sign;         /* Vertical rate sign. */
    int vert_rate;              /* Vertical rate. */
    int velocity;               /* Computed from EW and NS velocity. */

    /* DF 17, 18: Surface position (metype 5-8). */
    int movement;               /* Ground speed encoded value (0-124). */
    int movement_valid;         /* Movement field contains valid data. */
    int ground_track;           /* Ground track angle (0-360 degrees). */
    int ground_track_valid;     /* Ground track field contains valid data. */

    /* DF4, DF5, DF20, DF21 */
    int fs;                     /* Flight status for DF4,5,20,21 */
    int dr;                     /* Request extraction of downlink request. */
    int um;                     /* Request extraction of downlink request. */
    int identity;               /* 13 bits identity (Squawk). */

    /* Fields used by multiple message types. */
    int altitude, unit;
};

/* Structure for error syndrome lookup table entries. */
struct errorinfo {
    uint32_t syndrome;          /* CRC syndrome for this error pattern. */
    int bits;                   /* Number of bit errors (1 or 2). */
    int pos[MODES_MAX_BITERRORS]; /* Bit positions to correct. */
};

/* ============================ C embedding API ============================
 * These functions allow running the decoder inside another program
 * (see the C++ wrapper in src/cpp/dump1090pp.*). */

/* Run the whole decoder (everything main() does after option parsing).
 * Returns when dump1090RequestExit() is called or the input ends.
 * Configure the decoder by writing the Modes fields directly before
 * calling this function (modesInitConfig() provides sane defaults).
 * Returns 0 on a clean stop, -1 when the decoder could not start
 * (e.g. no RTLSDR device, missing input file, TCP port already in use);
 * it never calls exit(), so embedding processes keep running. */
int dump1090Run(void);

/* Request termination of a dump1090Run() loop started elsewhere. */
void dump1090RequestExit(void);

/* Loop hook: if set, the function is called from the decoder thread at
 * every background iteration (a few times per second).  It is the only
 * safe place to walk Modes.aircrafts without extra locking. */
typedef void (*dump1090_loop_hook_t)(void *context);
void dump1090SetLoopHook(dump1090_loop_hook_t hook, void *context);

/* Networking services (the listening TCP ports; see dump1090.c). */
#define MODES_NET_SERVICE_RAWO 0
#define MODES_NET_SERVICE_RAWI 1
#define MODES_NET_SERVICE_HTTP 2
#define MODES_NET_SERVICE_SBS 3
#define MODES_NET_SERVICES_NUM 4

struct modesNetService {
    char *descr;
    int *socket;
    int port;
};
extern struct modesNetService modesNetServices[MODES_NET_SERVICES_NUM];

/* =========================== dump1090 internals =========================== */

void showHelp(void);
void snipMode(int level);

void interactiveShowData(void);
struct aircraft* interactiveReceiveData(struct modesMessage *mm);
struct aircraft* interactiveFindAircraft(uint32_t addr);
void modesSendRawOutput(struct modesMessage *mm);
void modesSendSBSOutput(struct modesMessage *mm, struct aircraft *a);
void useModesMessage(struct modesMessage *mm);
int fixBitErrors(unsigned char *msg, int bits, int maxfix, int *fixedbits);
void modesInitErrorInfo(void);
int modesMessageLenByType(int type);

/* Receiver: async device callback shared by the RTLSDR path and the
 * HackRF input (hackrf_rx.c).  The buffer holds 'len' bytes of
 * interleaved unsigned 8-bit I/Q samples. */
void modesDeviceCallback(unsigned char *buf, uint32_t len, void *ctx);

/* Open the receiver selected by Modes.device_type (see dump1090.c);
 * sets Modes.device_used and returns 0, or -1 with a message on
 * stderr when no receiver is available. */
int modesInitInput(void);
void sigWinchCallback(int sig);
int getTermRows();
void decodeCPRSurface(struct aircraft *a, int fflag, int raw_lat, int raw_lon);
int decodeMovementField(int movement);
void modesInitConfig(void);
void modesInit(void);

#ifdef __cplusplus
}
#endif

#endif
