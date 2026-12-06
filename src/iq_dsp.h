/* iq_dsp.h -- offset tuning DSP shared by the HackRF input (hackrf_rx.c)
 * and the src/tools/iq_shift.c pipeline helper.
 *
 * The HackRF is a zero-IF (direct conversion) receiver: whatever sits at
 * the tuned frequency lands at 0 Hz in the baseband, right on top of
 * the receiver's DC offset spike (see the "DC offset" paragraph of the
 * HackRF documentation).  Tuning the LO exactly on 1090 MHz would put
 * that spike in the middle of the ADS-B spectrum.  Instead the LO is
 * tuned OFFSET from the signal (Modes.hackrf_freq_offset, default
 * +500 kHz) and the following two-stage digital chain, run on every
 * sample before it reaches the decoder, restores the signal:
 *
 *   1. DC blocker (per-channel IIR): y[n] = x[n] - x[n-1] + R*y[n-1].
 *      A ~1.6 kHz wide notch at 0 Hz removes the spike while it still
 *      sits at 0 Hz -- the signal, hundreds of kHz away, is untouched.
 *
 *   2. Complex rotator (NCO): every sample is multiplied by
 *      e^(j*2*pi*offset*n/rate), which moves the signal back to 0 Hz;
 *      any blocker leakage ends up at +offset, away from the signal.
 *
 * The HackRF documentation recommends exactly this technique ("offset
 * tuning" plus shifting the frequency back in the digital domain).
 * With offset 0 (hackrf_rx.c: --hackrf-offset 0) the whole chain is
 * skipped and the samples take the plain signed->unsigned path.
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * This DSP: BSD licensed as the original dump1090, see LICENSE.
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

#ifndef DUMP1090_IQ_DSP_H
#define DUMP1090_IQ_DSP_H

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* DC blocker pole: the notch at 0 Hz is (1-R)/(2*pi) * rate wide,
 * about 1.6 kHz at 2 Msps. */
#define IQ_DSP_DC_R 0.995

/* Renormalize the rotator phasor back to the unit circle after this
 * many samples, so rounding errors cannot accumulate. */
#define IQ_DSP_RENORM 4096

struct iqDsp {
    /* DC blocker state: previous input and output (per channel). */
    double prev_r, prev_i;      /* x[n-1] */
    double dc_r, dc_i;          /* y[n-1] */

    /* Rotator state: the current NCO phasor e^(j*2*pi*offset*n/rate)
     * and the per-sample step e^(j*2*pi*offset/rate).  The phasor is
     * advanced by one multiplication per sample. */
    double rot_r, rot_i;
    double step_r, step_i;
    int renorm;                 /* Samples left before renormalizing. */
};

/* Prepare the chain for a receiver tuned to signal+offset (the LO
 * offset theHackRF users enable to dodge the DC spike).  offset_hz
 * may be negative (LO below the signal); 0 turns the rotator into the
 * identity, leaving only the DC blocker. */
static inline void iqDspInit(struct iqDsp *d, int offset_hz, int rate_hz) {
    double w = 2.0 * M_PI * (double)offset_hz / (double)rate_hz;
    d->prev_r = 0.0; d->prev_i = 0.0;
    d->dc_r = 0.0; d->dc_i = 0.0;
    d->rot_r = 1.0; d->rot_i = 0.0;
    d->step_r = cos(w); d->step_i = sin(w);
    d->renorm = IQ_DSP_RENORM;
}

/* One signed 8-bit I/Q pair in, one signed 8-bit I/Q pair out
 * (clamped to [-128,127]); the caller adds the +128 offset of the
 * unsigned convention. */
static inline void iqDspProcess(struct iqDsp *d, int i_in, int q_in,
                                int *i_out, int *q_out) {
    double yr, yi, nr, ni, r, i;

    /* 1. DC blocker: notch at 0 Hz. */
    yr = (double)i_in - d->prev_r + IQ_DSP_DC_R * d->dc_r;
    yi = (double)q_in - d->prev_i + IQ_DSP_DC_R * d->dc_i;
    d->prev_r = (double)i_in; d->prev_i = (double)q_in;
    d->dc_r = yr; d->dc_i = yi;

    /* 2. Advance the NCO phasor (with periodic renormalization). */
    nr = d->rot_r * d->step_r - d->rot_i * d->step_i;
    ni = d->rot_r * d->step_i + d->rot_i * d->step_r;
    if (--d->renorm <= 0) {
        double mag = sqrt(nr*nr + ni*ni);
        nr /= mag; ni /= mag;
        d->renorm = IQ_DSP_RENORM;
    }
    d->rot_r = nr; d->rot_i = ni;

    /* 3. Rotate the sample: the signal returns to 0 Hz. */
    r = yr * nr - yi * ni;
    i = yr * ni + yi * nr;

    *i_out = (r < -128.0) ? -128 : (r > 127.0) ? 127 : (int)lrint(r);
    *q_out = (i < -128.0) ? -128 : (i > 127.0) ? 127 : (int)lrint(i);
}

#endif /* DUMP1090_IQ_DSP_H */
