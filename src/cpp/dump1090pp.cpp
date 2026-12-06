/* dump1090pp.cpp -- implementation of the C++11 wrapper.  See
 * dump1090pp.hpp for the API documentation.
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

#include "dump1090pp.hpp"

extern "C" {
#include "dump1090.h"
#include "asterix.h"
}

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace dump1090 {

Dump1090::Config::Config()
    : sac(0), sic(0), asterix_out("127.0.0.1:61021"),
      cat23_interval_sec(5), cat247_interval_sec(60), multicast_ttl(1),
      net_only(true), enable_net(true),
      net_ro_port(30002), net_ri_port(30001), net_sbs_port(30003),
      net_http_port(8080), check_crc(true), quiet(true) {
    device_type = "";
    hackrf_lna_db = 32;
    hackrf_vga_db = 30;
    hackrf_amp = false;
    hackrf_offset_hz = 500000;   /* DC spike workaround (iq_dsp.h). */
}

Dump1090::Dump1090()
    : running_(false), run_result_(0), s_cat21(0), s_cat23(0), s_cat247(0),
      last_aircraft_cb_ms_(0) {}

Dump1090::~Dump1090() {
    if (thread_ != nullptr) {
        requestStop();
        for (int i = 0; i < 60 && running_; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (running_) {
            std::fprintf(stderr,
                         "dump1090pp: decoder still running, detaching\n");
            thread_->detach();
        } else {
            thread_->join();
        }
        delete thread_;
        thread_ = nullptr;
    }
}

void Dump1090::setAsterixCallback(AsterixCallback cb) {
    asterix_cb_ = std::move(cb);
}

void Dump1090::setAircraftCallback(AircraftCallback cb) {
    aircraft_cb_ = std::move(cb);
}

void Dump1090::asterixHookTrampoline(const unsigned char* data, int len,
                                     int category, void* context) {
    static_cast<Dump1090*>(context)->handleAsterix(data, len, category);
}

void Dump1090::loopHookTrampoline(void* context) {
    static_cast<Dump1090*>(context)->handleLoop();
}

void Dump1090::handleAsterix(const unsigned char* data, int len, int category) {
    if (category == 21) s_cat21++;
    else if (category == 23) s_cat23++;
    else if (category == 247) s_cat247++;

    if (asterix_cb_) {
        AsterixPacket pkt;
        pkt.category = category;
        pkt.data = data;
        pkt.size = len;
        asterix_cb_(pkt);
    }
}

void Dump1090::handleLoop() {
    if (!aircraft_cb_) return;

    long long now = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
    if (now - last_aircraft_cb_ms_ < 1000) return;
    last_aircraft_cb_ms_ = now;

    std::vector<AircraftInfo> v;
    for (struct aircraft* a = Modes.aircrafts; a != nullptr; a = a->next) {
        AircraftInfo info;
        info.icao = a->addr;
        std::memcpy(info.flight, a->flight, sizeof(info.flight));
        info.altitude_ft = a->altitude;
        info.lat = a->lat;
        info.lon = a->lon;
        info.speed_kt = a->speed;
        info.track_deg = a->track;
        info.messages = a->messages;
        info.age_sec = static_cast<int>(std::time(nullptr) - a->seen);
        v.push_back(info);
    }
    aircraft_cb_(v);
}

bool Dump1090::start(std::string* err) {
    if (thread_ != nullptr || running_) {
        if (err)
            *err = "a decoder is already running in this process "
                   "(dump1090 uses a single global state)";
        return false;
    }
    if (!cfg_.asterix_out.empty() &&
        cfg_.asterix_out.find(':') == std::string::npos) {
        if (err) *err = "asterix_out must look like \"host:port\"";
        return false;
    }

    char* previous_out = Modes.asterix_out;
    char* previous_file = Modes.filename;
    modesInitConfig();   /* Sane defaults. */
    std::free(previous_out);
    std::free(previous_file);   /* Our copy, when start() was called before. */

    Modes.asterix_sac = cfg_.sac;
    Modes.asterix_sic = cfg_.sic;
    Modes.asterix_cat23_interval = cfg_.cat23_interval_sec;
    Modes.asterix_cat247_interval = cfg_.cat247_interval_sec;
    Modes.asterix_ttl = cfg_.multicast_ttl;
    if (!cfg_.asterix_out.empty()) {
        /* strdup is POSIX; roll our own to stay standard C++. */
        std::size_t n = cfg_.asterix_out.size();
        char* dest = static_cast<char*>(std::malloc(n + 1));
        if (dest == nullptr) {
            if (err) *err = "out of memory";
            return false;
        }
        std::memcpy(dest, cfg_.asterix_out.c_str(), n + 1);
        Modes.asterix_out = dest;
    }

    Modes.check_crc = cfg_.check_crc ? 1 : 0;
    Modes.quiet = cfg_.quiet ? 1 : 0;

    /* Receiver type (MODES_DEVICE_* in dump1090.h); must be set after
     * modesInitConfig(), which resets the defaults. */
    if (cfg_.device_type == "") {
        Modes.device_type = MODES_DEVICE_AUTO;
    } else if (cfg_.device_type == "rtlsdr") {
        Modes.device_type = MODES_DEVICE_RTLSDR;
    } else if (cfg_.device_type == "hackrf") {
        Modes.device_type = MODES_DEVICE_HACKRF;
    } else {
        if (err) *err = "device_type must be \"\", \"rtlsdr\" or \"hackrf\"";
        return false;
    }
    Modes.hackrf_lna_gain = cfg_.hackrf_lna_db;
    Modes.hackrf_vga_gain = cfg_.hackrf_vga_db;
    Modes.hackrf_amp = cfg_.hackrf_amp ? 1 : 0;
    Modes.hackrf_freq_offset = cfg_.hackrf_offset_hz;

    /* Input source, by priority: file, receiver, network-only.
     * (see the comments in dump1090pp.hpp). */
    Modes.net = cfg_.enable_net ? 1 : 0;
    Modes.net_only = 0;
    if (!cfg_.input_file.empty()) {
        std::size_t n = cfg_.input_file.size();
        char* file = static_cast<char*>(std::malloc(n + 1));
        if (file == nullptr) {
            if (err) *err = "out of memory";
            return false;
        }
        std::memcpy(file, cfg_.input_file.c_str(), n + 1);
        Modes.filename = file;
    } else if (!cfg_.use_device && cfg_.device_type.empty()) {
        Modes.net_only = cfg_.net_only ? 1 : 0;
    }
    if (Modes.net_only) Modes.net = 1;

    modesNetServices[MODES_NET_SERVICE_RAWO].port = cfg_.net_ro_port;
    modesNetServices[MODES_NET_SERVICE_RAWI].port = cfg_.net_ri_port;
    modesNetServices[MODES_NET_SERVICE_SBS].port = cfg_.net_sbs_port;
    modesNetServices[MODES_NET_SERVICE_HTTP].port = cfg_.net_http_port;

    s_cat21 = s_cat23 = s_cat247 = 0;
    run_result_ = 0;
    asterixSetPacketHook(&Dump1090::asterixHookTrampoline, this);
    dump1090SetLoopHook(&Dump1090::loopHookTrampoline, this);

    running_ = true;
    thread_ = new std::thread([this]() {
        run_result_ = dump1090Run();
        running_ = false;
    });
    return true;
}

void Dump1090::requestStop() {
    dump1090RequestExit();
}

bool Dump1090::waitForStop(std::chrono::milliseconds timeout) {
    if (thread_ == nullptr) return true;
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (running_ && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!running_) {
        thread_->join();
        delete thread_;
        thread_ = nullptr;
        return true;
    }
    return false;
}

} /* namespace dump1090 */
