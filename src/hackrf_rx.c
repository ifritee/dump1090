/* hackrf_rx.c -- HackRF One / PortaPack receiver input for dump1090.
 *
 * dump1090 was written for the RTLSDR dongles: it consumes 2 Msamples/s
 * of 8-bit unsigned interleaved I/Q centred on 1090 MHz (see
 * MODES_DEFAULT_RATE and computeMagnitudeVector()).  The HackRF
 * delivers exactly 2 Msamples/s (its minimum rate) of 8-bit SIGNED
 * samples, so with the default configuration the only conversion
 * needed is a +128 offset -- XOR 0x80 on every byte -- and the stream
 * feeds the very same decoder path used by the RTLSDR callback and
 * --ifile.
 *
 * The one HackRF-specific problem is the DC offset: it is a zero-IF
 * (direct conversion) receiver, so its DC offset spike sits exactly at
 * the tuned frequency.  Tuning the LO straight on 1090 MHz would put
 * that spike in the middle of the ADS-B spectrum.  By default the LO
 * is therefore tuned Modes.hackrf_freq_offset away (default +500 kHz)
 * and every sample goes through the iq_dsp.h chain -- a DC blocker
 * that removes the spike while it still sits at 0 Hz, then a complex
 * rotator that moves the signal back to 0 Hz -- before the usual
 * signed->unsigned conversion.  This is the "offset tuning" the
 * HackRF documentation recommends; --hackrf-offset 0 disables it and
 * tunes the LO directly on the signal.
 *
 * The code is compiled only when CMake finds the libhackrf development
 * files (-DHAVE_HACKRF; disable with -DNOHACKRF=ON).  Selected with
 * --device-type hackrf, or by the automatic selection when no RTLSDR
 * dongle is present.  Gains: the HackRF LNA (IF) gain takes 0-40 dB in
 * 8 dB steps and the baseband (VGA) gain 0-62 dB in 2 dB steps; start
 * from the defaults (--hackrf-lna 32 --hackrf-vga 30) and raise them
 * for a quiet site / a small antenna, enable --hackrf-amp for the ~11
 * dB front-end amplifier.
 *
 * A PortaPack (with the Mayhem firmware) must be switched to HackRF
 * mode over USB before dump1090 can see it: run the HackRF application
 * on the PortaPack, then replug the USB cable.  In that mode the
 * PortaPack behaves exactly like a HackRF One on the host.
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * HackRF input: BSD licensed as the original dump1090, see LICENSE.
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
#include <sys/types.h>
#include <unistd.h>

#include "dump1090.h"
#include "hackrf_rx.h"
#include "iq_dsp.h"

#ifdef HAVE_HACKRF
#include <libhackrf/hackrf.h>

static hackrf_device *hackrf_dev = NULL;
static int hackrf_lib_inited = 0;

/* Offset tuning state (see iq_dsp.h); initialized by modesInitHackRF()
 * and persisting across the libhackrf transfer callbacks. */
static struct iqDsp hackrf_dsp;

/* libhackrf calls this on its own transfer thread -- exactly the role
 * rtlsdr_read_async() has for the RTLSDR path.  'transfer->buffer'
 * holds interleaved SIGNED 8-bit I/Q samples.  With offset tuning
 * enabled every pair first passes through the DC blocker + rotator
 * chain (which returns signed samples centred back on the signal);
 * the +128 offset (XOR 0x80 byte-wise) turns them into the unsigned
 * RTLSDR convention in place either way. */
static int hackrfRxCallback(hackrf_transfer *t) {
    unsigned char *p = t->buffer;
    int len = t->valid_length;
    int j;

    if (Modes.exit) return 1;   /* Tell libhackrf to stop the stream. */

    if (Modes.hackrf_freq_offset) {
        for (j = 0; j + 1 < len; j += 2) {
            int i, q;
            iqDspProcess(&hackrf_dsp,
                (int)(signed char)p[j], (int)(signed char)p[j+1], &i, &q);
            p[j] = (unsigned char)(i + 128);
            p[j+1] = (unsigned char)(q + 128);
        }
        for (; j < len; j++) p[j] ^= 0x80;   /* Trailing odd byte. */
    } else {
        for (j = 0; j < len; j++) p[j] ^= 0x80;
    }

    modesDeviceCallback(p, len, NULL);
    return 0;
}

static void hackrfFail(const char *what, int result) {
    fprintf(stderr, "HackRF: %s failed: %s (%d)\n", what,
        hackrf_error_name((enum hackrf_error) result), result);
}

/* Round a gain in dB to a valid step of the MAX2837. */
static int snapGain(int db, int max, int step) {
    if (db < 0) db = 0;
    if (db > max) db = max;
    return ((db + step/2) / step) * step;
}

int modesInitHackRF(void) {
    int result, lna, vga;
    int64_t lo;

    /* The offset must keep the signal well inside the sampled band:
     * |offset| is checked against the Nyquist limit; in practice stay
     * in the 300-600 kHz range (see README.md, section 3.4). */
    if (Modes.hackrf_freq_offset <= -MODES_DEFAULT_RATE/2 ||
        Modes.hackrf_freq_offset >= MODES_DEFAULT_RATE/2) {
        fprintf(stderr, "HackRF: --hackrf-offset %d Hz is out of range;"
                        " use a value between -900000 and 900000 Hz"
                        " (500000 recommended, 0 disables).\n",
            Modes.hackrf_freq_offset);
        return -1;
    }

    if (!hackrf_lib_inited) {
        result = hackrf_init();
        if (result != HACKRF_SUCCESS) {
            hackrfFail("hackrf_init()", result);
            return -1;
        }
        hackrf_lib_inited = 1;
    }

    result = hackrf_open(&hackrf_dev);
    if (result != HACKRF_SUCCESS) {
        hackrfFail("hackrf_open()", result);
        fprintf(stderr,
            "No HackRF device found: check the USB cable.\n"
            "A PortaPack must be switched to HackRF mode first (run the\n"
            "HackRF application on the PortaPack, then replug USB).\n");
        return -1;
    }

    /* 2 Msps is the HackRF minimum sample rate and exactly what
     * dump1090 wants; libhackrf also selects a matching baseband
     * filter (1.75 MHz, enough for the ~1.3 MHz wide ADS-B pulses). */
    result = hackrf_set_sample_rate(hackrf_dev, MODES_DEFAULT_RATE);
    if (result != HACKRF_SUCCESS) goto failed;

    /* Keep the LO away from the signal: a zero-IF receiver puts its
     * DC offset spike exactly on the tuned frequency, so with the LO on
     * 1090 MHz the spike would sit in the middle of the ADS-B
     * spectrum.  The signal is moved back to the centre digitally
     * (iq_dsp.h) in the receive callback. */
    lo = (int64_t)Modes.freq + (int64_t)Modes.hackrf_freq_offset;
    result = hackrf_set_freq(hackrf_dev, (uint64_t)lo);
    if (result != HACKRF_SUCCESS) goto failed;

    if (Modes.hackrf_freq_offset)
        iqDspInit(&hackrf_dsp, Modes.hackrf_freq_offset, MODES_DEFAULT_RATE);

    lna = snapGain(Modes.hackrf_lna_gain, 40, 8);
    vga = snapGain(Modes.hackrf_vga_gain, 62, 2);
    result = hackrf_set_lna_gain(hackrf_dev, (uint32_t) lna);
    if (result != HACKRF_SUCCESS) goto failed;
    result = hackrf_set_vga_gain(hackrf_dev, (uint32_t) vga);
    if (result != HACKRF_SUCCESS) goto failed;
    if (Modes.hackrf_amp) {
        result = hackrf_set_amp_enable(hackrf_dev, 1);
        if (result != HACKRF_SUCCESS) goto failed;
    }

    result = hackrf_start_rx(hackrf_dev, hackrfRxCallback, NULL);
    if (result != HACKRF_SUCCESS) goto failed;

    if (Modes.hackrf_freq_offset) {
        fprintf(stderr, "HackRF: LO %.3f MHz (%+d kHz offset tuning,"
                        " DC blocker + digital shift back to %.3f MHz),"
                        " %d Msps, LNA %d dB, VGA %d dB, RF amp %s\n",
            (double)lo / 1000000.0, Modes.hackrf_freq_offset / 1000,
            Modes.freq / 1000000.0, MODES_DEFAULT_RATE / 1000000, lna, vga,
            Modes.hackrf_amp ? "on" : "off");
    } else {
        fprintf(stderr, "HackRF: LO %.1f MHz (no offset: the DC spike sits"
                        " on the signal), %d Msps, LNA %d dB, VGA %d dB,"
                        " RF amp %s\n",
            (double)lo / 1000000.0, MODES_DEFAULT_RATE / 1000000, lna, vga,
            Modes.hackrf_amp ? "on" : "off");
    }
    return 0;

failed:
    hackrfFail("configuration", result);
    hackrfInputShutdown();
    return -1;
}

/* Called from the reader thread: wait for dump1090RequestExit() (or a
 * streaming error), then release the device. */
void hackrfRxWait(void) {
    while (!Modes.exit) {
        int streaming = hackrf_is_streaming(hackrf_dev);
        if (streaming != HACKRF_TRUE) {
            if (!Modes.quiet)
                fprintf(stderr, "HackRF: streaming stopped: %s\n",
                    hackrf_error_name((enum hackrf_error) streaming));
            break;
        }
        usleep(100000);     /* 100 ms */
    }
    hackrfInputShutdown();
}

/* Stop streaming and release the device.  Safe to call twice. */
void hackrfInputShutdown(void) {
    if (hackrf_dev == NULL) return;
    hackrf_stop_rx(hackrf_dev);
    hackrf_close(hackrf_dev);
    hackrf_dev = NULL;
    if (hackrf_lib_inited) {
        hackrf_exit();
        hackrf_lib_inited = 0;
    }
}

#endif /* HAVE_HACKRF */
