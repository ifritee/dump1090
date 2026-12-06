/* dump1090pp.hpp -- C++11 wrapper around the dump1090 C core.
 *
 * The class runs the whole decoder (SDR/file/networking, Mode S decoding,
 * the classic outputs and the ASTERIX output) on an internal thread and
 * exposes:
 *
 *   - configuration of the decoder and of the ASTERIX output,
 *   - an ASTERIX callback that receives every Cat 021/023/247 block the
 *     decoder produces (the very same datagrams that are sent on UDP),
 *   - an aircraft list callback invoked about once a second with a
 *     snapshot of the tracked aircraft.
 *
 * Design notes:
 *
 *   - dump1090 is a single-instance program: its state lives in one
 *     global 'Modes' structure (see dump1090.h).  Therefore at most ONE
 *     Dump1090 object can be running in a process.  Starting a second
 *     one fails.
 *
 *   - Callbacks are invoked from the decoder thread.  They must be fast
 *     and must not call back into the wrapper (no requestStop() etc.).
 *
 *   - The wrapper does not own the UDP socket: when asterix_out is
 *     configured the C core sends the datagrams itself, and the
 *     callback simply observes them.
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * C++ wrapper: BSD licensed as the original dump1090, see LICENSE.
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

#ifndef DUMP1090PP_HPP
#define DUMP1090PP_HPP

#include <cstdint>
#include <string>
#include <vector>
#include <thread>
#include <functional>
#include <chrono>

namespace dump1090 {

/* One ASTERIX block handed to the callback.  'category' is 21, 23 or
 * 247; 'data' points to the complete block ([category][length][records])
 * and stays valid only during the callback. */
struct AsterixPacket {
    int category;
    const unsigned char* data;
    int size;
};

/* Snapshot of one tracked aircraft.  altitude_ft / speed_kt / track_deg
 * are 0 when unknown, lat/lon are 0,0 when unknown (this mirrors the
 * conventions of the interactive view of dump1090). */
struct AircraftInfo {
    uint32_t icao;
    char flight[9];
    int altitude_ft;
    double lat, lon;
    int speed_kt;
    int track_deg;
    long long messages;
    int age_sec;
};

class Dump1090 {
public:
    struct Config {
        Config();

        /* ASTERIX output (see asterix.c). */
        int sac;                    /* System Area Code (default 0). */
        int sic;                    /* System Identification Code (default 0). */
        std::string asterix_out;    /* "host:port", empty = no ASTERIX. */
        int cat23_interval_sec;     /* 0 disables (default 5). */
        int cat247_interval_sec;    /* 0 disables (default 60). */
        int multicast_ttl;          /* For multicast destinations (default 1). */

        /* Input source.  Exactly one is used, by priority:
         *   1. input_file non-empty -- read I/Q samples from this file
         *      ('-' = standard input), like the --ifile option;
         *   2. a receiver -- when use_device is true or device_type below
         *      is non-empty: 'rtlsdr' when the build has RTLSDR support,
         *      'hackrf' for the HackRF One / PortaPack input (see
         *      device_type); the automatic selection tries the RTLSDR
         *      first and then falls back to the HackRF;
         *   3. net_only true (default) -- no local input, the decoder
         *      listens on the raw input TCP port (default 30001).
         * net_only = false without a file/device is equivalent to
         * use_device = true. */
        bool use_device;          /* Open a receiver (default false). */
        std::string input_file;   /* Read samples from this file (default ""). */
        bool net_only;              /* No device / file, feed via TCP (default true). */
        /* Receiver type for case 2 above: "" = automatic (RTLSDR first,
         * then HackRF), "rtlsdr", or "hackrf" (a HackRF One or a
         * PortaPack switched to HackRF mode; needs a build with
         * libhackrf support). */
        std::string device_type;
        int hackrf_lna_db;        /* HackRF LNA gain, dB, 0-40 in 8 dB steps
                                     (default 32). */
        int hackrf_vga_db;        /* HackRF VGA gain, dB, 0-62 in 2 dB steps
                                     (default 30). */
        bool hackrf_amp;          /* HackRF ~11 dB front-end amplifier
                                     (default false). */
        int hackrf_offset_hz;     /* HackRF LO offset tuning against the DC
                                     offset spike (default 500000): the LO is
                                     tuned this far away from the signal and
                                     the signal is shifted back digitally;
                                     0 tunes the LO on the signal. */
        bool enable_net;            /* TCP servers: raw in/out, SBS, HTTP (default true). */
        int net_ro_port;            /* 30002 */
        int net_ri_port;            /* 30001 */
        int net_sbs_port;           /* 30003 */
        int net_http_port;          /* 8080 */
        bool check_crc;             /* Discard broken-CRC messages (default true). */
        bool quiet;                 /* Suppress decoder messages on stdout/stderr
                                       (default true for library use; set false
                                       to see every decoded Mode S message). */
    };

    typedef std::function<void(const AsterixPacket&)> AsterixCallback;
    typedef std::function<void(const std::vector<AircraftInfo>&)> AircraftCallback;

    Dump1090();
    ~Dump1090();

    /* Configure and start the decoder on its own thread.
     * Returns false (with *err filled) on a configuration error, e.g.
     * an invalid asterix_out address or a second instance. */
    bool start(std::string* err = nullptr);

    /* Ask the decoder to stop and wait for the thread to finish. */
    void requestStop();
    bool waitForStop(std::chrono::milliseconds timeout =
                         std::chrono::milliseconds(3000));

    bool isRunning() const { return running_; }

    /* Result of the last decoder run: 0 = stopped normally (or is still
     * running), -1 = the decoder could not start (e.g. no RTLSDR device,
     * missing input file, a TCP port already in use by another process). */
    int runResult() const { return run_result_; }

    /* Must be set before start(). */
    void configure(const Config& cfg) { cfg_ = cfg; }
    void setAsterixCallback(AsterixCallback cb);

    /* Snapshot of the tracked aircraft, invoked about once per second
     * while the decoder runs.  Note that dump1090 maintains the aircraft
     * list only while it is actually needed -- i.e. when the ASTERIX
     * output is enabled, in interactive mode, or with HTTP/SBS clients
     * connected (see useModesMessage() in dump1090.c).  With
     * asterix_out = "" the callback will see an empty list even though
     * messages are being decoded (use --verbose in the demo to see
     * them). */
    void setAircraftCallback(AircraftCallback cb);

    /* Counters of ASTERIX blocks produced since start(). */
    long long cat21Sent() const { return s_cat21; }
    long long cat23Sent() const { return s_cat23; }
    long long cat247Sent() const { return s_cat247; }

private:
    static void asterixHookTrampoline(const unsigned char* data, int len,
                                      int category, void* context);
    static void loopHookTrampoline(void* context);

    void handleAsterix(const unsigned char* data, int len, int category);
    void handleLoop();

    Config cfg_;
    AsterixCallback asterix_cb_;
    AircraftCallback aircraft_cb_;

    std::thread* thread_ = nullptr;
    volatile bool running_ = false;
    volatile int run_result_ = 0;
    long long s_cat21;
    long long s_cat23;
    long long s_cat247;
    long long last_aircraft_cb_ms_;
};

} /* namespace dump1090 */

#endif
