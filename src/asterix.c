/* asterix.c -- ASTERIX output for dump1090 (Categories 021, 023 and 247).
 *
 * See asterix.h for a description of what is implemented here and for the
 * list of reference EUROCONTROL documents.  The reader is assumed to be
 * familiar with the ASTERIX basics: a "block" is [category (1 byte)]
 * [length (2 bytes, including the 3 header bytes)] followed by one or more
 * "records".  A record is a Field Specification (FSPEC) byte sequence (7
 * presence bits per byte plus an FX extension bit) followed by the data
 * items in the order defined by the category's User Application Profile
 * (UAP).
 *
 * Cat 021 v2.1 UAP (only the FRNs this encoder can emit are listed):
 *   FRN  1: I021/010  Data Source Identifier (SAC/SIC)
 *   FRN  2: I021/040  Target Report Descriptor
 *   FRN  5: I021/071  Time of Applicability for Position
 *   FRN  6: I021/130  Position in WGS-84 Co-ordinates
 *   FRN  8: I021/072  Time of Applicability for Velocity
 *   FRN 11: I021/080  Target Address
 *   FRN 12: I021/073  Time of Message Reception for Position
 *   FRN 14: I021/075  Time of Message Reception for Velocity
 *   FRN 16: I021/140  Geometric Height
 *   FRN 17: I021/090  Quality Indicators
 *   FRN 21: I021/145  Flight Level
 *   FRN 24: I021/155  Barometric Vertical Rate
 *   FRN 25: I021/157  Geometric Vertical Rate
 *   FRN 26: I021/160  Airborne Ground Vector
 *   FRN 28: I021/077  Time of ASTERIX Report Transmission
 *   FRN 29: I021/170  Target Identification
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * ASTERIX additions: BSD licensed as the original dump1090, see LICENSE.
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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "dump1090.h"
#include "asterix.h"

/* ============================== Module state ============================== */

static int asterix_fd = -1;              /* Connected UDP socket. */
static struct sockaddr_in asterix_dest; /* Parsed destination. */

static long long asterix_next_cat23 = 0; /* Next Cat 023 heartbeat (ms). */
static long long asterix_next_cat247 = 0;/* Next Cat 247 announce (ms). */

long long asterix_stat_cat21 = 0;
long long asterix_stat_cat23 = 0;
long long asterix_stat_cat247 = 0;
long long asterix_stat_bytes = 0;

static asterix_packet_hook_t asterix_hook = NULL;
static void *asterix_hook_context = NULL;

/* Position is considered current for this many milliseconds (the same
 * even/odd pairing window used by the CPR decoder in dump1090.c). */
#define ASTERIX_POSITION_MAX_AGE_MS 10000

/* ============================ Utility functions =========================== */

static long long astMstime(void) {
    struct timeval tv;
    long long mst;

    gettimeofday(&tv, NULL);
    mst = ((long long)tv.tv_sec)*1000;
    mst += tv.tv_usec/1000;
    return mst;
}

/* ICAO 6-bit charset used by ADS-B (identical to the one in dump1090.c). */
static const char astAISCharset[] =
    "?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? ???????????????0123456789??????";

/* Convert one character into its 6-bit ICAO value, 0 if unknown. */
static int astCharToSixBit(int c) {
    int j;
    for (j = 0; j < 64; j++)
        if (astAISCharset[j] == c) return j;
    return 0;
}

/* ========================= Buffer and record helpers ====================== */

#define ASTERIX_MAX_PACKET 512
#define ASTERIX_MAX_FRN    49    /* Cat 021 v2.1 UAP: 48 FRNs + SP. */

/* A growable octet buffer. */
typedef struct astBuf {
    unsigned char buf[ASTERIX_MAX_PACKET];
    int len;
} astBuf;

static void astPutByte(astBuf *b, unsigned v) {
    if (b->len < (int)sizeof(b->buf)) b->buf[b->len++] = (unsigned char)(v & 0xFF);
}

static void astPutU16(astBuf *b, unsigned v) {
    astPutByte(b, v >> 8);
    astPutByte(b, v);
}

static void astPutU24(astBuf *b, uint32_t v) {
    astPutByte(b, v >> 16);
    astPutByte(b, v >> 8);
    astPutByte(b, v);
}

static void astPutSigned(astBuf *b, long v, int bits) {
    /* Store an integer in two's complement over 'bits' bits,
     * big endian.  The caller is responsible for clamping v into range. */
    int j;
    for (j = bits / 8 - 1; j >= 0; j--)
        astPutByte(b, (v >> (8 * j)) & 0xFF);
}

/* A record under construction: the FRN presence bitmap plus the item
 * octets appended in UAP order. */
typedef struct astRecord {
    uint64_t frnBits;    /* Bit (frn-1) set => item with that FRN present. */
    astBuf body;
} astRecord;

static void astRecordInit(astRecord *r) {
    r->frnBits = 0;
    r->body.len = 0;
}

static void astSetFrn(astRecord *r, int frn) {
    if (frn >= 1 && frn <= ASTERIX_MAX_FRN)
        r->frnBits |= (uint64_t)1 << (frn - 1);
}

/* Serialize a record into a complete ASTERIX block:
 * [category][length (2)] [FSPEC...] [body...].  Returns the total length
 * or 0 on buffer overflow. */
static int astRecordToBlock(int category, astRecord *r,
                             unsigned char *out, int outSize)
{
    int maxFrn = 0, fspecBytes, total, idx, b, k;

    for (int j = 1; j <= ASTERIX_MAX_FRN; j++)
        if (r->frnBits & ((uint64_t)1 << (j - 1))) maxFrn = j;

    fspecBytes = maxFrn ? ((maxFrn + 6) / 7) : 1;
    total = 3 + fspecBytes + r->body.len;
    if (total > outSize) return 0;

    out[0] = (unsigned char)category;
    out[1] = (unsigned char)(total >> 8);
    out[2] = (unsigned char)(total & 0xFF);

    idx = 3;
    for (b = 0; b < fspecBytes; b++) {
        int byte = 0;
        for (k = 0; k < 7; k++) {
            int frn = 7 * b + k + 1;
            if (r->frnBits & ((uint64_t)1 << (frn - 1)))
                byte |= 1 << (7 - k);
        }
        if (b < fspecBytes - 1) byte |= 1; /* FX: more FSPEC bytes. */
        out[idx++] = (unsigned char)byte;
    }
    memcpy(out + idx, r->body.buf, r->body.len);
    return total;
}

/* Send a complete ASTERIX block on UDP and to the packet hook.
 * sendto() is used on an unconnected socket on purpose: if no receiver
 * is listening yet, the ICMP port-unreachable error is silently ignored
 * instead of failing (and dropping) the next transmission, as would
 * happen on a connect()ed UDP socket. */
static void astSendBlock(const unsigned char *block, int len, int category) {
    if (category == 21) asterix_stat_cat21++;
    else if (category == 23) asterix_stat_cat23++;
    else if (category == 247) asterix_stat_cat247++;
    asterix_stat_bytes += len;

    if (asterix_hook != NULL)
        asterix_hook(block, len, category, asterix_hook_context);

    if (asterix_fd != -1) {
        if (sendto(asterix_fd, block, len, 0,
                   (struct sockaddr *)&asterix_dest,
                   sizeof(asterix_dest)) != len) {
            /* UDP send errors (e.g. a destination that is currently
             * not listening) are non-fatal: we just keep transmitting. */
        }
    }

    if (Modes.debug & MODES_DEBUG_ASTERIX) {
        printf("--- ASTERIX Cat %d (%d bytes): ", category, len);
        for (int j = 0; j < len; j++) printf("%02X", block[j]);
        printf("\n");
        fflush(stdout);
    }
}

/* ============================== Time helpers ============================== */

/* Convert a wall-clock time in ms-since-epoch into the ASTERIX time of
 * day: 24 bits, LSB = 1/128 s, counting from the last midnight UTC. */
static uint32_t astTimeOfDay128(long long msepoch) {
    long long msday = msepoch % 86400000LL;
    if (msday < 0) msday += 86400000LL;
    return (uint32_t)((msday * 128LL) / 1000LL) & 0xFFFFFF;
}

/* =========================== Category 021 items =========================== */

/* FRN numbers of the Cat 021 v2.1 UAP for the items we emit. */
enum {
    I021_010 = 1,   /* Data Source Identifier */
    I021_040 = 2,   /* Target Report Descriptor */
    I021_071 = 5,   /* Time of Applicability for Position */
    I021_130 = 6,   /* Position in WGS-84 */
    I021_072 = 8,   /* Time of Applicability for Velocity */
    I021_080 = 11,  /* Target Address */
    I021_073 = 12,  /* Time of Message Reception for Position */
    I021_075 = 14,  /* Time of Message Reception for Velocity */
    I021_140 = 16,  /* Geometric Height */
    I021_090 = 17,  /* Quality Indicators */
    I021_145 = 21,  /* Flight Level */
    I021_155 = 24,  /* Barometric Vertical Rate */
    I021_157 = 25,  /* Geometric Vertical Rate */
    I021_160 = 26,  /* Airborne Ground Vector */
    I021_077 = 28,  /* Time of ASTERIX Report Transmission */
    I021_170 = 29   /* Target Identification */
};

/* NIC (Navigation Integrity Category, DO-260B) of an airborne position
 * message as a function of its type code. 0 = no information. */
static int astNicFromTypecode(int tc) {
    switch (tc) {
    case 9:  case 10: case 20: case 21: return 11;
    case 11: case 12:                 return 10;
    case 13: case 14:                 return 9;
    case 15: case 16:                 return 8;
    case 17:                          return 7;
    case 18:                          return 6;
    case 22:                          return 0;
    default:                          return 0;
    }
}

/* Everything a Cat 021 record can carry.  Fields with a 'have*' flag are
 * only transmitted when the source squitter actually provided them. */
typedef struct {
    unsigned sac, sic;

    int havePosition;
    double lat, lon;

    int haveBaroAltitude;     /* From an airborne position message, ft. */
    int baroAltitude;
    int haveGeometricAltitude;/* From a GNSS-height position message, ft. */
    int geometricAltitude;

    int haveGroundVector;     /* Subtypes 1/2 of the velocity message. */
    int groundSpeed;          /* knots */
    double trackAngle;        /* degrees, true */

    int haveVerticalRate;
    int verticalRate;         /* ft/min, signed */
    int verticalRateGeometric;/* 1 -> I021/157, 0 -> I021/155 */

    int nacv;                 /* 0 = unknown */
    int nic;                  /* 0 = unknown */

    int haveTargetId;
    char targetId[9];         /* 8 characters from BDS 0,8 */

    unsigned targetAddress;

    long long timePosition;   /* ms since epoch of the position squitter */
    long long timeVelocity;   /* ms since epoch of the velocity squitter */
} cat21Fields;

/* Append one Cat 021 item (in UAP order) and set its FSPEC bit. */
static void astCat21Put010(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_010);
    astPutByte(&r->body, f->sac);
    astPutByte(&r->body, f->sic);
}

static void astCat21Put040(astRecord *r, const cat21Fields *f) {
    /* Target Report Descriptor, first part only:
     * ATP=0 (24-bit ICAO address), ARC=0 (25 ft), RC=0, RAB=0. */
    (void)f;
    astSetFrn(r, I021_040);
    astPutByte(&r->body, 0x00);
}

static void astCat21Put071(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_071);
    astPutU24(&r->body, astTimeOfDay128(f->timePosition));
}

static void astCat21Put130(astRecord *r, const cat21Fields *f) {
    /* Latitude and longitude, 24 bits each, LSB = 180/2^23 degrees. */
    astSetFrn(r, I021_130);
    long latv = lround(f->lat * 8388608.0 / 180.0);
    long lonv = lround(f->lon * 8388608.0 / 180.0);
    if (latv >  8388607) latv =  8388607;
    if (latv < -8388608) latv = -8388608;
    if (lonv >  8388607) lonv =  8388607;
    if (lonv < -8388608) lonv = -8388608;
    astPutSigned(&r->body, latv, 24);
    astPutSigned(&r->body, lonv, 24);
}

static void astCat21Put072(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_072);
    astPutU24(&r->body, astTimeOfDay128(f->timeVelocity));
}

static void astCat21Put080(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_080);
    astPutU24(&r->body, f->targetAddress & 0xFFFFFF);
}

static void astCat21Put073(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_073);
    astPutU24(&r->body, astTimeOfDay128(f->timePosition));
}

static void astCat21Put075(astRecord *r, const cat21Fields *f) {
    astSetFrn(r, I021_075);
    astPutU24(&r->body, astTimeOfDay128(f->timeVelocity));
}

static void astCat21Put140(astRecord *r, const cat21Fields *f) {
    /* Geometric Height: 16 bits, two's complement, LSB = 25/4 ft. */
    astSetFrn(r, I021_140);
    long v = lround(f->geometricAltitude / 6.25);
    if (v >  32767) v =  32767;
    if (v < -32768) v = -32768;
    astPutSigned(&r->body, v, 16);
}

static void astCat21Put090(astRecord *r, const cat21Fields *f) {
    /* Quality Indicators, primary subfield only (1 byte):
     * NUCr/NACv (3 bits), NUCp/NIC (4 bits), FX=0. */
    astSetFrn(r, I021_090);
    astPutByte(&r->body, ((f->nacv & 7) << 5) | ((f->nic & 15) << 1));
}

static void astCat21Put145(astRecord *r, const cat21Fields *f) {
    /* Flight Level: 16 bits, two's complement, LSB = 1/4 FL. */
    astSetFrn(r, I021_145);
    long v = lround(f->baroAltitude / 25.0);
    if (v >  32767) v =  32767;
    if (v < -32768) v = -32768;
    astPutSigned(&r->body, v, 16);
}

static void astCat21PutVerticalRate(astRecord *r, const cat21Fields *f) {
    /* I021/155 (barometric) or I021/157 (geometric), 16 bits:
     * RE (1 bit) + 15-bit two's complement value, LSB = 25/4 ft/min. */
    long v = lround(f->verticalRate / 6.25);
    if (v >  16383) v =  16383;
    if (v < -16384) v = -16384;
    unsigned re = 0; /* Range exceeded: never (values are clamped). */
    unsigned u = ((unsigned)v) & 0x7FFF;
    astSetFrn(r, f->verticalRateGeometric ? I021_157 : I021_155);
    astPutByte(&r->body, (re << 7) | ((u >> 8) & 0x7F));
    astPutByte(&r->body, u & 0xFF);
}

static void astCat21Put160(astRecord *r, const cat21Fields *f) {
    /* Airborne Ground Vector: RE + GS (LSB 2^-14 NM/s) + TA (LSB 360/2^16). */
    astSetFrn(r, I021_160);
    long gs = lround(f->groundSpeed * 16384.0 / 3600.0);
    if (gs < 0) gs = 0;
    if (gs > 32767) gs = 32767;
    unsigned ta = (unsigned)lround(f->trackAngle * 65536.0 / 360.0) & 0xFFFF;
    unsigned re = 0;
    unsigned u = (unsigned)gs;
    astPutByte(&r->body, (re << 7) | ((u >> 8) & 0x7F));
    astPutByte(&r->body, u & 0xFF);
    astPutU16(&r->body, ta);
}

static void astCat21Put077(astRecord *r, const cat21Fields *f) {
    (void)f;
    astSetFrn(r, I021_077);
    astPutU24(&r->body, astTimeOfDay128(astMstime()));
}

static void astCat21Put170(astRecord *r, const cat21Fields *f) {
    /* Target Identification: 8 chars, 48 bits, ICAO 6-bit code.  The
     * 6-bit characters are NOT byte aligned: pack them into a 48-bit
     * integer and transmit it as 6 octets, big endian. */
    unsigned long long v = 0;
    int j;
    for (j = 0; j < 8; j++)
        v = (v << 6) | (unsigned)astCharToSixBit((unsigned char)f->targetId[j]);
    astSetFrn(r, I021_170);
    for (j = 5; j >= 0; j--)
        astPutByte(&r->body, (v >> (8 * j)) & 0xFF);
}

/* Build and send one Cat 021 record with the fields that are actually
 * available, in strict UAP order. */
static void asterixSendCat21(cat21Fields *f) {
    astRecord r;
    unsigned char block[ASTERIX_MAX_PACKET];
    int len;

    astRecordInit(&r);
    astCat21Put010(&r, f);
    astCat21Put040(&r, f);
    if (f->havePosition)    astCat21Put071(&r, f);
    if (f->havePosition)    astCat21Put130(&r, f);
    if (f->haveGroundVector) astCat21Put072(&r, f);
    astCat21Put080(&r, f);
    if (f->havePosition)    astCat21Put073(&r, f);
    if (f->haveGroundVector) astCat21Put075(&r, f);
    if (f->haveGeometricAltitude) astCat21Put140(&r, f);
    if (f->nacv || f->nic)  astCat21Put090(&r, f);
    if (f->haveBaroAltitude) astCat21Put145(&r, f);
    if (f->haveVerticalRate) astCat21PutVerticalRate(&r, f);
    if (f->haveGroundVector) astCat21Put160(&r, f);
    astCat21Put077(&r, f);
    if (f->haveTargetId)    astCat21Put170(&r, f);

    len = astRecordToBlock(21, &r, block, sizeof(block));
    if (len > 0) astSendBlock(block, len, 21);
}

/* ======================= Category 021 per-message hook ==================== */

void asterixOnModeSMessage(struct modesMessage *mm) {
    struct aircraft *a;
    cat21Fields f;
    unsigned addr;

    if (asterix_fd == -1 || mm == NULL) return;
    if (mm->msgtype != 17 && mm->msgtype != 18) return; /* Only ADS-B (ES). */

    addr = ((unsigned)mm->aa1 << 16) | ((unsigned)mm->aa2 << 8) |
           (unsigned)mm->aa3;

    /* Common fields. */
    memset(&f, 0, sizeof(f));
    f.sac = Modes.asterix_sac & 0xFF;
    f.sic = Modes.asterix_sic & 0xFF;
    f.targetAddress = addr;
    f.timePosition = mm->timestamp;
    f.timeVelocity = mm->timestamp;

    a = interactiveFindAircraft(addr);

    if (mm->metype >= 1 && mm->metype <= 4) {
        /* Aircraft identification (BDS 0,8): a record with the callsign. */
        f.haveTargetId = 1;
        memcpy(f.targetId, mm->flight, sizeof(f.targetId) - 1);
        f.targetId[8] = '\0';
        asterixSendCat21(&f);
    } else if ((mm->metype >= 9 && mm->metype <= 18) ||
               (mm->metype >= 20 && mm->metype <= 22)) {
        /* Airborne position (baro altitude for TC 9-18, GNSS
         * height for TC 20-22). */
        int qBit = mm->msg[5] & 1;    /* Q bit of the AC field. */
        long long now = astMstime();

        /* Include the position when CPR decoding produced one that is
         * still reasonably fresh. */
        if (a != NULL && (a->lat != 0 || a->lon != 0)) {
            long long latestCpr = (a->even_cprtime > a->odd_cprtime) ?
                                  a->even_cprtime : a->odd_cprtime;
            if (now - latestCpr <= ASTERIX_POSITION_MAX_AGE_MS) {
                f.havePosition = 1;
                f.lat = a->lat;
                f.lon = a->lon;
            }
        }
        if (qBit) {
            if (mm->metype <= 18) {
                f.haveBaroAltitude = 1;
                f.baroAltitude = mm->altitude;
            } else {
                f.haveGeometricAltitude = 1;
                f.geometricAltitude = mm->altitude;
            }
        }
        f.nic = astNicFromTypecode(mm->metype);
        asterixSendCat21(&f);
    } else if (mm->metype == 19 && (mm->mesub == 1 || mm->mesub == 2)) {
        /* Airborne ground velocity.  ICAO bit numbering: NACv is
         * transmitted in message bits 42..44 (masks 0x70/0x40/0x20 of
         * msg[5]). */
        f.nacv = (mm->msg[5] & 0x70) >> 4;
        f.haveGroundVector = 1;
        f.groundSpeed = mm->velocity;
        f.trackAngle = mm->heading;
        if (mm->vert_rate > 0) {   /* 0 in the field means "no information". */
            int actual = (mm->vert_rate - 1) * 64;
            f.haveVerticalRate = 1;
            f.verticalRate = (mm->vert_rate_sign == 0) ? actual : -actual;
            f.verticalRateGeometric = mm->vert_rate_source;
        }
        asterixSendCat21(&f);
    }
    /* Other ES types (test messages, aircraft status, target state,
     * operational status) are not converted -- Cat 021 v2.1 has no item
     * for their content that this implementation populates. */
}

/* =========================== Category 023 (stub) ========================= */

/* Cat 023 v1.2 UAP:
 *   FRN 1: I023/010  Data Source Identifier
 *   FRN 2: I023/000  Report Type
 *   FRN 3: I023/015  Service Type and Identification
 *   FRN 4: I023/070  Time of Day
 *   FRN 5: I023/100  Ground Station Status
 *   FRN 6: I023/101  Service Configuration
 *   FRN 7: I023/200  Operational Range
 *   FRN 8: I023/110  Service Status
 *   FRN 9: I023/120  Service Statistics
 */

/* Ground Station Status report (I023/000 = 1). */
static void asterixSendCat23StationStatus(void) {
    astRecord r;
    unsigned char block[ASTERIX_MAX_PACKET];
    int len;

    astRecordInit(&r);

    /* I023/010 Data Source Identifier. */
    astSetFrn(&r, 1);
    astPutByte(&r.body, Modes.asterix_sac & 0xFF);
    astPutByte(&r.body, Modes.asterix_sic & 0xFF);

    /* I023/000 Report Type: 1 = ground station status report. */
    astSetFrn(&r, 2);
    astPutByte(&r.body, 0x01);

    /* I023/070 Time of Day. */
    astSetFrn(&r, 4);
    astPutU24(&r.body, astTimeOfDay128(astMstime()));

    /* I023/100 Ground Station Status, two subfields:
     * byte 1: NOGO=0, ODP=0, OXT=0, MSC=0, TSV=1 (no external time
     *         source is used -- see the documentation), SPO=0, RN=0, FX=1
     * byte 2: GSSP = reporting period in seconds (7 bits, 1..127),
     *         bit 0 = FX, always 0 (no further extension).  GSSP
     *         occupies bits 7..1 of the byte: it must be shifted left
     *         by one, otherwise an odd period would set FX and the
     *         record would be rejected as malformed. */
    astSetFrn(&r, 5);
    {
        int gssp = Modes.asterix_cat23_interval;
        if (gssp < 1) gssp = 1;
        if (gssp > 127) gssp = 127;
        astPutByte(&r.body, 0x09);
        astPutByte(&r.body, ((unsigned)gssp << 1) & 0xFE);
    }

    len = astRecordToBlock(23, &r, block, sizeof(block));
    if (len > 0) astSendBlock(block, len, 23);
}

/* Service Status report (I023/000 = 2). */
static void asterixSendCat23ServiceStatus(void) {
    astRecord r;
    unsigned char block[ASTERIX_MAX_PACKET];
    int len;

    astRecordInit(&r);

    /* I023/010 Data Source Identifier. */
    astSetFrn(&r, 1);
    astPutByte(&r.body, Modes.asterix_sac & 0xFF);
    astPutByte(&r.body, Modes.asterix_sic & 0xFF);

    /* I023/000 Report Type: 2 = service status report. */
    astSetFrn(&r, 2);
    astPutByte(&r.body, 0x02);

    /* I023/015 Service Type and Identification:
     * SID = 0, STYP = 2 (ADS-B Extended Squitter). */
    astSetFrn(&r, 3);
    astPutByte(&r.body, 0x02);

    /* I023/070 Time of Day. */
    astSetFrn(&r, 4);
    astPutU24(&r.body, astTimeOfDay128(astMstime()));

    /* I023/101 Service Configuration, primary part only:
     * byte 1: RP = report period for Cat 021 reports (1/2 s units).
     *         0 = no fixed period is reported because dump1090 emits
     *         Cat 021 records on data updates, not on a fixed timer.
     * byte 2: SC = 0 (no service class information), FX = 0. */
    astSetFrn(&r, 6);
    astPutByte(&r.body, 0x00);
    astPutByte(&r.body, 0x00);

    /* I023/110 Service Status:
     * spare (4 bits), STAT = 4 (Normal), FX = 0. */
    astSetFrn(&r, 8);
    astPutByte(&r.body, 0x08);

    len = astRecordToBlock(23, &r, block, sizeof(block));
    if (len > 0) astSendBlock(block, len, 23);
}

/* =========================== Category 247 items =========================== */

/* Cat 247 v1.2 UAP:
 *   FRN 1: I247/010  Data Source Identifier
 *   FRN 2: I247/015  Service Identification
 *   FRN 3: I247/140  Time of Day
 *   FRN 4: I247/550  Category Version Number Report
 */

static void asterixSendCat247(void) {
    astRecord r;
    unsigned char block[ASTERIX_MAX_PACKET];
    int len;

    astRecordInit(&r);

    /* I247/010 Data Source Identifier. */
    astSetFrn(&r, 1);
    astPutByte(&r.body, Modes.asterix_sac & 0xFF);
    astPutByte(&r.body, Modes.asterix_sic & 0xFF);

    /* I247/015 Service Identification: 0 (the single service of dump1090). */
    astSetFrn(&r, 2);
    astPutByte(&r.body, 0x00);

    /* I247/140 Time of Day. */
    astSetFrn(&r, 3);
    astPutU24(&r.body, astTimeOfDay128(astMstime()));

    /* I247/550 Category Version Number Report:
     * the versions this station actually implements. */
    astSetFrn(&r, 4);
    astPutByte(&r.body, 3);        /* REP = 3 entries. */
    astPutByte(&r.body, 21);      /* Cat 021, edition 2.1 */
    astPutByte(&r.body, 2);
    astPutByte(&r.body, 1);
    astPutByte(&r.body, 23);      /* Cat 023, edition 1.2 */
    astPutByte(&r.body, 1);
    astPutByte(&r.body, 2);
    astPutByte(&r.body, 247);     /* Cat 247, edition 1.2 */
    astPutByte(&r.body, 1);
    astPutByte(&r.body, 2);

    len = astRecordToBlock(247, &r, block, sizeof(block));
    if (len > 0) astSendBlock(block, len, 247);
}

/* ============================ Initialization ============================== */

int asterixEnabled(void) {
    return Modes.asterix_out != NULL;
}

void asterixSetPacketHook(asterix_packet_hook_t hook, void *context) {
    asterix_hook = hook;
    asterix_hook_context = context;
}

void asterixInit(void) {
    char *addr, *colon;
    char host[256];
    int port;

    if (Modes.asterix_out == NULL) return;   /* Disabled. */

    addr = Modes.asterix_out;
    colon = strrchr(addr, ':');
    if (colon == NULL) {
        fprintf(stderr, "asterix: invalid --asterix-out value '%s': "
                        "expected <host:port>\n", addr);
        exit(1);
    }
    if ((size_t)(colon - addr) >= sizeof(host)) {
        fprintf(stderr, "asterix: host name too long in '%s'\n", addr);
        exit(1);
    }
    memcpy(host, addr, colon - addr);
    host[colon - addr] = '\0';
    port = atoi(colon + 1);
    if (port <= 0 || port > 65535) {
        fprintf(stderr, "asterix: invalid UDP port in '%s'\n", addr);
        exit(1);
    }

    memset(&asterix_dest, 0, sizeof(asterix_dest));
    asterix_dest.sin_family = AF_INET;
    asterix_dest.sin_port = htons((unsigned short)port);
    if (inet_pton(AF_INET, host, &asterix_dest.sin_addr) != 1) {
        fprintf(stderr, "asterix: invalid IPv4 host '%s' in '%s' "
                        "(DNS names are not supported)\n", host, addr);
        exit(1);
    }

    asterix_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (asterix_fd == -1) {
        fprintf(stderr, "asterix: error creating UDP socket: %s\n",
                strerror(errno));
        exit(1);
    }

    /* For multicast destinations set the TTL (default 1, i.e. local
     * network), and enable the loopback of our own transmissions so
     * local consumers on the same host can also receive them. */
    if ((ntohl(asterix_dest.sin_addr.s_addr) & 0xF0000000u) == 0xE0000000u) {
        unsigned char ttl = (unsigned char)Modes.asterix_ttl;
        unsigned char loop = 1;
        setsockopt(asterix_fd, IPPROTO_IP, IP_MULTICAST_TTL,
                   &ttl, sizeof(ttl));
        setsockopt(asterix_fd, IPPROTO_IP, IP_MULTICAST_LOOP,
                   &loop, sizeof(loop));
    }

    /* The socket is deliberately left unconnected: sendto() ignores the
     * ICMP errors that would otherwise make the next transmission fail
     * when the receiver is not up yet. */

    /* Send the periodic reports immediately, then at their intervals. */
    asterix_next_cat23 = 0;
    asterix_next_cat247 = 0;

    if (!Modes.quiet)
        fprintf(stderr, "asterix: Cat 021 v2.1 / Cat 023 v1.2 / Cat 247 v1.2 "
                        "output enabled, destination UDP %s:%d\n",
                inet_ntoa(asterix_dest.sin_addr), port);
}

/* ============================ Periodic tasks ============================== */

void asterixPeriodicTasks(void) {
    long long now;

    if (asterix_fd == -1) return;
    now = astMstime();

    if (Modes.asterix_cat23_interval > 0 && now >= asterix_next_cat23) {
        asterixSendCat23StationStatus();
        asterixSendCat23ServiceStatus();
        asterix_next_cat23 = now + Modes.asterix_cat23_interval * 1000LL;
    }

    if (Modes.asterix_cat247_interval > 0 && now >= asterix_next_cat247) {
        asterixSendCat247();
        asterix_next_cat247 = now + Modes.asterix_cat247_interval * 1000LL;
    }
}
