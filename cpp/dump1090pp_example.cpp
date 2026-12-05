/* dump1090pp_example.cpp -- demo of the C++ wrapper around dump1090.
 *
 * The program starts the decoder in "net only" mode (no RTLSDR hardware
 * needed) with the ASTERIX output enabled, then:
 *
 *   - prints every ASTERIX block it produces; Cat 021 records are decoded
 *     by a small built-in parser and shown as a readable target report,
 *   - prints the tracked aircraft list about once a second,
 *   - after N seconds (default 15, or the value of argv[1]) it stops the
 *     decoder cleanly and prints a summary.
 *
 * Feed it Mode S messages on TCP port 30001 (raw input, one "*HEX;" per
 * line), e.g.:
 *
 *   ./dump1090pp 30 &
 *   tools/asterix_test.py --feed-only
 *
 * or simply point the decoder at an RTLSDR receiver (set net_only=false).
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * C++ wrapper demo: BSD licensed as the original dump1090, see LICENSE.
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

#include "dump1090pp.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <thread>
#include <chrono>

using dump1090::Dump1090;
using dump1090::AsterixPacket;
using dump1090::AircraftInfo;

/* ================= A small Cat 021 v2.1 demo parser ==================== */

/* The ICAO 6-bit character set (same table as in dump1090.c). */
static const char kAisCharset[] =
    "?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? ???????????????0123456789??????";

namespace {

/* Fields of a Cat 021 record that this demo parser understands.  It
 * walks the FSPEC against the v2.1 UAP and decodes exactly the items
 * asterix.c emits; an unknown item stops the parsing (a full parser
 * needs the complete item catalogue of the standard). */
struct Cat21 {
    int sac = 0, sic = 0;
    unsigned addr = 0;
    bool hasPos = false;
    double lat = 0, lon = 0;
    bool hasFL = false;
    double fl = 0;
    bool hasGeo = false;
    double geo = 0;
    bool hasGS = false;
    double gs = 0, track = 0;
    bool hasVR = false;
    double vr = 0;
    char callsign[9] = {0};
};

bool parseCat21(const unsigned char* d, int len, Cat21& c) {
    if (len < 4 || d[0] != 21) return false;
    int total = (d[1] << 8) | d[2];
    if (total < 4 || total > len) return false;

    /* Count the FSPEC bytes. */
    int nFspec = 0;
    while (3 + nFspec < total) {
        unsigned char b = d[3 + nFspec];
        nFspec++;
        if (!(b & 1)) break;   /* FX = 0: last FSPEC byte. */
    }

    const unsigned char* p = d + 3 + nFspec;
    const unsigned char* end = d + total;
    int frn = 0;

    for (int f = 0; f < nFspec; f++) {
        unsigned char b = d[3 + f];
        for (int k = 0; k < 7; k++) {
            frn++;
            if (!(b & (0x80 >> k))) continue;
            if (p >= end) return false;
            switch (frn) {
            case 1:   /* I021/010 SAC/SIC */
                c.sac = *p++;
                c.sic = *p++;
                break;
            case 2:    /* I021/040 TRD (always 1 byte in our encoder) */
                p++;
                break;
            case 5:   /* I021/071 Time of Applicability for Position */
            case 8:   /* I021/072 Time of Applicability for Velocity */
            case 12:  /* I021/073 Time of Message Reception for Position */
            case 14:  /* I021/075 Time of Message Reception for Velocity */
            case 28:  /* I021/077 Time of ASTERIX Report Transmission */
                p += 3;
                break;
            case 6: {  /* I021/130 Position in WGS-84 */
                long lat = (p[0] << 16) | (p[1] << 8) | p[2];
                long lon = (p[3] << 16) | (p[4] << 8) | p[5];
                if (lat & 0x800000) lat -= (1L << 24);
                if (lon & 0x800000) lon -= (1L << 24);
                c.lat = lat * 180.0 / 8388608.0;
                c.lon = lon * 180.0 / 8388608.0;
                c.hasPos = true;
                p += 6;
                break;
            }
            case 11:  /* I021/080 Target Address */
                c.addr = (p[0] << 16) | (p[1] << 8) | p[2];
                p += 3;
                break;
            case 16: { /* I021/140 Geometric Height */
                short v = static_cast<short>((p[0] << 8) | p[1]);
                c.geo = v * 6.25;
                c.hasGeo = true;
                p += 2;
                break;
            }
            case 17:  /* I021/090 Quality Indicators (1 byte in ours) */
                p++;
                break;
            case 21: { /* I021/145 Flight Level */
                short v = static_cast<short>((p[0] << 8) | p[1]);
                c.fl = v * 0.25;
                c.hasFL = true;
                p += 2;
                break;
            }
            case 24:   /* I021/155 Barometric Vertical Rate */
            case 25: { /* I021/157 Geometric Vertical Rate */
                int v = ((p[0] & 0x7F) << 8) | p[1];
                if (v & 0x4000) v -= 0x8000;
                c.vr = v * 6.25;
                c.hasVR = true;
                p += 2;
                break;
            }
            case 26: { /* I021/160 Airborne Ground Vector */
                unsigned gs = ((p[0] & 0x7F) << 8) | p[1];
                unsigned ta = (p[2] << 8) | p[3];
                c.gs = gs * 3600.0 / 16384.0;
                c.track = ta * 360.0 / 65536.0;
                c.hasGS = true;
                p += 4;
                break;
            }
            case 29: { /* I021/170 Target Identification */
                unsigned long long v = 0;
                for (int j = 0; j < 6; j++) v = (v << 8) | p[j];
                p += 6;
                for (int j = 0; j < 8; j++)
                    c.callsign[j] =
                        kAisCharset[(v >> (42 - 6 * j)) & 0x3F];
                c.callsign[8] = 0;
                break;
            }
            default:
                /* Item outside the set produced by asterix.c. */
                return false;
            }
        }
    }
    return true;
}

}  // namespace

/* ============================== the demo ================================ */

static volatile sig_atomic_t g_stop = 0;
static void onSigInt(int) { g_stop = 1; }

int main(int argc, char** argv) {
    int runSeconds = (argc > 1) ? std::atoi(argv[1]) : 15;

    Dump1090 decoder;

    Dump1090::Config cfg;
    cfg.sac = 0;
    cfg.sic = 1;
    cfg.asterix_out = "127.0.0.1:61021";  /* Set to "" to disable UDP. */
    cfg.cat23_interval_sec = 2;
    cfg.cat247_interval_sec = 2;
    cfg.net_only = true;   /* No RTLSDR needed: feed via TCP port 30001. */
    cfg.enable_net = true;
    decoder.configure(cfg);

    decoder.setAsterixCallback([](const AsterixPacket& pkt) {
        if (pkt.category == 21) {
            Cat21 c;
            if (!parseCat21(pkt.data, pkt.size, c)) {
                std::printf("[cat21] %d bytes "
                            "(contains items outside the demo parser)\n",
                            pkt.size);
                return;
            }
            std::printf("[cat21] %06X", c.addr);
            if (c.callsign[0]) std::printf("  \"%s\"", c.callsign);
            if (c.hasPos) std::printf("  pos %.5f/%.5f", c.lat, c.lon);
            if (c.hasFL) std::printf("  FL %.0f", c.fl);
            if (c.hasGeo) std::printf("  geo %.0f ft", c.geo);
            if (c.hasGS) std::printf("  %.0f kt @ %.0f deg", c.gs, c.track);
            if (c.hasVR) std::printf("  %+.0f ft/min", c.vr);
            std::printf("\n");
        } else if (pkt.category == 23) {
            std::printf("[cat23] ground station / service status, %d bytes\n",
                        pkt.size);
        } else if (pkt.category == 247) {
            std::printf("[cat247] version number announcement, %d bytes\n",
                        pkt.size);
        }
    });

    decoder.setAircraftCallback(
        [](const std::vector<AircraftInfo>& list) {
            std::printf("-- tracked aircraft: %zu\n", list.size());
            for (const auto& a : list) {
                std::printf("   %06X  %-8s  %6d ft  %.4f/%.4f  %3d kt  "
                            "%3d deg\n",
                            a.icao, a.flight, a.altitude_ft, a.lat, a.lon,
                            a.speed_kt, a.track_deg);
            }
        });

    std::signal(SIGINT, onSigInt);

    std::string err;
    if (!decoder.start(&err)) {
        std::fprintf(stderr, "failed to start dump1090: %s\n", err.c_str());
        return 1;
    }
    std::printf("dump1090pp demo running for %d seconds.\n"
                "  - feed Mode S messages to TCP 127.0.0.1:30001, e.g.:\n"
                "      python3 tools/asterix_test.py --feed-only\n"
                "  - the same ASTERIX blocks are sent to UDP 127.0.0.1:61021\n",
                runSeconds);

    for (int i = 0; i < runSeconds * 10 && !g_stop; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    decoder.requestStop();
    decoder.waitForStop(std::chrono::milliseconds(3000));
    std::printf("stopped: Cat21=%lld Cat23=%lld Cat247=%lld blocks\n",
                decoder.cat21Sent(), decoder.cat23Sent(),
                decoder.cat247Sent());
    return 0;
}
