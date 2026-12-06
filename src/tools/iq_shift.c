/* iq_shift -- signed->unsigned 8-bit I/Q conversion with offset tuning,
 * for HackRF pipelines:
 *
 *   hackrf_transfer -r - -f 1090500000 -s 2000000 -a 0 -l 32 -g 30 -p 0 \
 *       | ./iq_shift --shift 500000 \
 *       | ./dump1090 --ifile - --net --interactive \
 *             --asterix-out 127.0.0.1:61021
 *
 * The HackRF is a zero-IF receiver: its DC offset spike sits exactly at
 * the tuned frequency.  hackrf_transfer is therefore given the LO 500 kHz
 * away from 1090 MHz (see -f above), so that the spike falls beside the
 * ADS-B signal instead of on top of it; this helper then undoes the
 * offset -- running exactly the DSP of the native input (hackrf_rx.c,
 * shared through iq_dsp.h):
 *
 *   stdin:  interleaved SIGNED 8-bit I/Q (hackrf_transfer convention)
 *           1. DC blocker: removes the spike while it is at 0 Hz
 *           2. rotator: moves the signal back to 0 Hz
 *   stdout: interleaved UNSIGNED 8-bit I/Q (RTLSDR convention, the format
 *           dump1090 --ifile expects)
 *
 * Options (all optional):
 *   --rate <hz>    sample rate of the stream (default 2000000)
 *   --shift <hz>   LO offset used at capture, undone here
 *                  (default 500000; 0 = no shift)
 *   --no-dc        disable the DC blocker (with --shift 0 this makes
 *                  iq_shift equivalent to s8tou8)
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * This helper: BSD licensed as the original dump1090, see LICENSE.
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

#include "iq_dsp.h"

static void usage(const char *prog) {
    fprintf(stderr,
        "Usage: %s [--rate <hz>] [--shift <hz>] [--no-dc] < signed_iq > unsigned_iq\n"
        "  --rate <hz>   sample rate of the input stream (default 2000000)\n"
        "  --shift <hz>  LO offset used at capture, undone digitally\n"
        "                (default 500000; 0 = no shift)\n"
        "  --no-dc       disable the DC blocker\n"
        "Example:\n"
        "  hackrf_transfer -r - -f 1090500000 -s 2000000 -a 0 -l 32 -g 30 -p 0 \\\n"
        "      | %s --shift 500000 \\\n"
        "      | ./dump1090 --ifile - --net --asterix-out 127.0.0.1:61021\n",
        prog, prog);
}

int main(int argc, char **argv) {
    int rate = 2000000;
    int shift = 500000;
    int dc = 1;
    int j;
    struct iqDsp dsp;
    unsigned char buf[65536];
    size_t n, k;

    for (j = 1; j < argc; j++) {
        if (!strcmp(argv[j], "--rate") && j + 1 < argc) {
            rate = atoi(argv[++j]);
        } else if (!strcmp(argv[j], "--shift") && j + 1 < argc) {
            shift = atoi(argv[++j]);
        } else if (!strcmp(argv[j], "--no-dc")) {
            dc = 0;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    if (rate <= 0) {
        fprintf(stderr, "iq_shift: --rate must be positive\n");
        return 1;
    }
    if (shift <= -rate / 2 || shift >= rate / 2) {
        fprintf(stderr, "iq_shift: --shift %d is out of range for a %d Hz"
                        " stream; use a value between -%d and %d Hz"
                        " (500000 recommended, 0 disables).\n",
            shift, rate, rate / 2 - 100000, rate / 2 - 100000);
        return 1;
    }

    if (shift || dc) iqDspInit(&dsp, shift, rate);

    while ((n = fread(buf, 1, sizeof buf, stdin)) > 0) {
        if (shift || dc) {
            for (k = 0; k + 1 < n; k += 2) {
                int i, q;
                iqDspProcess(&dsp,
                    (int)(signed char)buf[k], (int)(signed char)buf[k+1],
                    &i, &q);
                buf[k] = (unsigned char)(i + 128);
                buf[k+1] = (unsigned char)(q + 128);
            }
            for (; k < n; k++) buf[k] ^= 0x80;   /* Trailing odd byte. */
        } else {
            for (k = 0; k < n; k++) buf[k] ^= 0x80;
        }
        if (fwrite(buf, 1, n, stdout) != n) {
            perror("iq_shift: write");
            return 1;
        }
    }
    if (ferror(stdin)) {
        perror("iq_shift: read");
        return 1;
    }
    return 0;
}
