/* dump1090pp_example.cpp -- demo of the C++ wrapper around dump1090.
 *
 * The program starts the decoder with the ASTERIX output enabled, then:
 *
 *   - prints every ASTERIX block it produces; Cat 021 records are decoded
 *     by a small built-in parser and shown as a readable target report,
 *   - prints the tracked aircraft list about once a second,
 *   - after N seconds (default 30, or the value of the trailing numeric
 *     argument) it stops the decoder cleanly and prints a summary.
 *
 * The input source is chosen with the usual dump1090-like options:
 *
 *   ./dump1090pp --device ...      read from the RTLSDR receiver
 *   ./dump1090pp --ifile FILE ...  read I/Q samples from a file
 *   ./dump1090pp [options] 30 &    net-only mode (default): feed Mode S
 *                                  messages to the raw input TCP port
 *                                  30001, one "*HEX;" per line, e.g. with
 *                                  src/tools/asterix_test.py --feed-only
 *
 * See --help for the full option list.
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

static void usage(void) {
    std::printf(
    "Usage: dump1090pp [options] [seconds]\n\n"
    "Runs the dump1090 decoder in-process, prints every ASTERIX block it\n"
    "produces (Cat 021 is decoded by a small built-in parser) and shows the\n"
    "tracked aircraft list about once a second.\n\n"
    "Input source (default: --net-only):\n"
    "  --net-only             no local input: feed Mode S messages to the raw\n"
    "                         input TCP port, one '*HEX;' message per line\n"
    "  --device               read from the RTLSDR receiver (needs a build\n"
    "                         with RTLSDR support)\n"
    "  --hackrf               read from a HackRF One / PortaPack in HackRF mode\n"
    "                         (needs a build with libhackrf support)\n"
    "  --lna <db>             HackRF LNA gain, 0-40 dB in 8 dB steps (default 32)\n"
    "  --vga <db>             HackRF VGA gain, 0-62 dB in 2 dB steps (default 30)\n"
    "  --amp                  enable the HackRF front-end RF amplifier\n"
    "  --offset <hz>          HackRF LO offset tuning against the DC offset\n"
    "                         spike (default 500000; 0 = LO on the signal)\n"
    "  --ifile <file>         read I/Q samples from a file ('-' = stdin)\n\n"
    "ASTERIX output (default: UDP 127.0.0.1:61021):\n"
    "  --asterix-out <h:p>    UDP destination; 'none' disables the UDP output\n"
    "  --asterix-sac <n>      System Area Code (default 0)\n"
    "  --asterix-sic <n>      System Identification Code (default 1)\n"
    "  --asterix-cat23 <sec>  Cat 023 interval, 0 = off (default 5)\n"
    "  --asterix-cat247 <sec> Cat 247 interval, 0 = off (default 60)\n"
    "  --asterix-ttl <n>      multicast TTL (default 1)\n\n"
    "TCP services (default: on):\n"
    "  --no-net               disable the TCP ports (except in --net-only)\n"
    "  --net-ro-port <n>      raw output port        (default 30002)\n"
    "  --net-ri-port <n>      raw input port        (default 30001)\n"
    "  --net-sbs-port <n>     Basestation output port (default 30003)\n"
    "  --net-http-port <n>    HTTP port             (default 8080)\n\n"
    "Other:\n"
    "  --verbose              print every decoded Mode S message\n"
    "  --help                 this help\n"
    "  seconds                run duration, 0 = until Ctrl+C (default 30)\n\n"
    "Examples:\n"
    "  ./dump1090pp --hackrf --asterix-out 127.0.0.1:61021\n"
    "  ./dump1090pp --device --asterix-out 127.0.0.1:61021\n"
    "  ./dump1090pp 60 &\n"
    "     python3 src/tools/asterix_test.py --feed-only   # feed TCP port 30001\n");
}

int main(int argc, char** argv) {
    Dump1090::Config cfg;
    int runSeconds = 30;
    bool netOnly = true;      /* The default input mode. */
    bool verbose = false;

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        const char* val = (i + 1 < argc) ? argv[i + 1] : NULL;

        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else if (a == "--net-only") {
            netOnly = true;
        } else if (a == "--device") {
            netOnly = false;
            cfg.use_device = true;
        } else if (a == "--hackrf") {
            netOnly = false;
            cfg.device_type = "hackrf";
            cfg.use_device = true;
        } else if (a == "--lna" && val) {
            i++;
            cfg.hackrf_lna_db = std::atoi(val);
        } else if (a == "--vga" && val) {
            i++;
            cfg.hackrf_vga_db = std::atoi(val);
        } else if (a == "--amp") {
            cfg.hackrf_amp = true;
        } else if (a == "--offset" && val) {
            i++;
            cfg.hackrf_offset_hz = std::atoi(val);
        } else if (a == "--ifile" && val) {
            i++;
            netOnly = false;
            cfg.input_file = val;
        } else if (a == "--asterix-out" && val) {
            i++;
            cfg.asterix_out = (std::string(val) == "none") ? "" : val;
        } else if (a == "--asterix-sac" && val) {
            i++;
            cfg.sac = std::atoi(val);
        } else if (a == "--asterix-sic" && val) {
            i++;
            cfg.sic = std::atoi(val);
        } else if (a == "--asterix-cat23" && val) {
            i++;
            cfg.cat23_interval_sec = std::atoi(val);
        } else if (a == "--asterix-cat247" && val) {
            i++;
            cfg.cat247_interval_sec = std::atoi(val);
        } else if (a == "--asterix-ttl" && val) {
            i++;
            cfg.multicast_ttl = std::atoi(val);
        } else if (a == "--net") {
            cfg.enable_net = true;
        } else if (a == "--no-net") {
            cfg.enable_net = false;
        } else if (a == "--net-ro-port" && val) {
            i++;
            cfg.net_ro_port = std::atoi(val);
        } else if (a == "--net-ri-port" && val) {
            i++;
            cfg.net_ri_port = std::atoi(val);
        } else if (a == "--net-sbs-port" && val) {
            i++;
            cfg.net_sbs_port = std::atoi(val);
        } else if (a == "--net-http-port" && val) {
            i++;
            cfg.net_http_port = std::atoi(val);
        } else if (a == "--verbose") {
            verbose = true;
        } else if (!a.empty() && a[0] != '-' &&
                   a.find_first_not_of("0123456789") == std::string::npos) {
            runSeconds = std::atoi(a.c_str());
        } else {
            std::fprintf(stderr, "Unknown or incomplete option '%s'.\n\n",
                         a.c_str());
            usage();
            return 1;
        }
    }

    cfg.net_only = netOnly;
    cfg.quiet = !verbose;

    Dump1090 decoder;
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

    /* Say clearly where the decoder takes its data from: the classic
     * confusion is "periodic Cat 023/247 but zero aircraft", which simply
     * means no Mode S messages reach the decoder. */
    std::printf("dump1090pp demo, running for %s (Ctrl+C to stop).\n",
                runSeconds ? "the given number of seconds" : "ever");
    std::printf("  input  : ");
    if (!cfg.input_file.empty())
        std::printf("I/Q samples from file '%s'\n", cfg.input_file.c_str());
    else if (cfg.device_type == "hackrf")
        std::printf("HackRF One / PortaPack (LNA %d dB, VGA %d dB%s)\n",
                    cfg.hackrf_lna_db, cfg.hackrf_vga_db,
                    cfg.hackrf_amp ? ", RF amp on" : "");
    else if (cfg.use_device)
        std::printf("RTLSDR receiver\n");
    else
        std::printf("TCP raw input port %d, one Mode S message '*HEX;' "
                    "per line\n", cfg.net_ri_port);
    if (cfg.net_only) {
        std::printf("  feed it e.g. with: python3 src/tools/asterix_test.py "
                    "--feed-only\n");
        std::printf("             or:    echo '*8D40621D58C804...;' | nc "
                    "127.0.0.1 %d\n", cfg.net_ri_port);
    }
    if (!cfg.asterix_out.empty())
        std::printf("  asterix: UDP %s (SAC %d, SIC %d), cat23 %ds, "
                    "cat247 %ds\n", cfg.asterix_out.c_str(), cfg.sac,
                    cfg.sic, cfg.cat23_interval_sec,
                    cfg.cat247_interval_sec);
    else
        std::printf("  asterix: callback only (no UDP output)\n");
    if (cfg.net_only || cfg.enable_net)
        std::printf("  tcp    : in %d, out %d, SBS %d, HTTP %d\n",
                    cfg.net_ri_port, cfg.net_ro_port, cfg.net_sbs_port,
                    cfg.net_http_port);
    else
        std::printf("  tcp    : disabled\n");
    std::fflush(stdout);   /* Keep the banner ahead of any decoder output. */

    /* Wait for the requested duration, but exit earlier when the decoder
     * itself dies (e.g. no RTLSDR device found, TCP port already in use). */
    bool hinted = false;
    for (int i = 0; (runSeconds == 0 || i < runSeconds * 10) && !g_stop; i++) {
        if (!decoder.isRunning()) break;
        if (!hinted && cfg.net_only && i > 50 && decoder.cat21Sent() == 0) {
            hinted = true;
            std::printf("-- hint: no Mode S messages received on TCP port %d "
                        "after %d s.\n", cfg.net_ri_port, i / 10);
            std::printf("   connect a data source to this port (one\n"
                        "   '*HEX;' per line), or restart this demo with\n"
                        "   --hackrf / --device for a receiver, or --ifile\n"
                        "   to replay an I/Q capture.\n");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    decoder.requestStop();
    decoder.waitForStop(std::chrono::milliseconds(3000));
    if (decoder.runResult() != 0) {
        std::fprintf(stderr, "dump1090pp: the decoder exited with an error, "
                             "see the messages above.\n");
        return 1;
    }
    std::printf("stopped: Cat21=%lld Cat23=%lld Cat247=%lld blocks\n",
                decoder.cat21Sent(), decoder.cat23Sent(),
                decoder.cat247Sent());
    return 0;
}
