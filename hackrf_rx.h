/* hackrf_rx.h -- optional HackRF One / PortaPack input (libhackrf).
 *
 * The input is implemented in hackrf_rx.c and compiled in only when the
 * Makefile finds the libhackrf development files (-DHAVE_HACKRF).  It is
 * selected at runtime with --device-type hackrf (see dump1090.c), with
 * the gain options --hackrf-lna, --hackrf-vga and --hackrf-amp; the C++
 * wrapper exposes the same knobs in its Config (cpp/dump1090pp.hpp).
 *
 * The HackRF streams exactly like an RTLSDR from the decoder point of
 * view: 2 Msamples/s of 8-bit interleaved I/Q centred on 1090 MHz.  The
 * only difference is the sample format -- signed (HackRF) versus
 * unsigned (RTLSDR convention) -- and that is a +128 offset applied on
 * the fly, byte by byte.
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

#ifndef DUMP1090_HACKRF_RX_H
#define DUMP1090_HACKRF_RX_H

#ifdef HAVE_HACKRF

/* Open the HackRF, configure it for the 2 Msps ADS-B capture and start
 * streaming (the samples are handed to the decoder by hackrf_rx.c
 * itself).  The LO is tuned to Modes.freq + Modes.hackrf_freq_offset
 * (default +500 kHz): the zero-IF HackRF puts its DC offset spike on
 * the tuned frequency, so the signal is kept away from it and moved
 * back to 0 Hz digitally (see iq_dsp.h); --hackrf-offset 0 tunes the
 * LO directly on the signal.  Returns 0 on success, -1 on failure,
 * with the reason printed on stderr; it never calls exit(). */
int modesInitHackRF(void);

/* Block the caller (the reader thread, see dump1090.c) until
 * dump1090RequestExit() is called or the stream stops on its own, then
 * release the device. */
void hackrfRxWait(void);

/* Stop streaming and release the device immediately (error paths, a
 * second call is a no-op). */
void hackrfInputShutdown(void);

#endif /* HAVE_HACKRF */
#endif /* DUMP1090_HACKRF_RX_H */
