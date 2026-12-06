/* s8tou8 -- convert signed 8-bit I/Q to unsigned 8-bit on the fly.
 *
 * The HackRF (hackrf_transfer -r -) streams interleaved SIGNED 8-bit
 * samples, while dump1090 expects the RTLSDR convention: unsigned
 * 8-bit with the centre at 127/128.  The difference is a +128 offset,
 * which is an XOR 0x80 on every byte:
 *
 *   hackrf_transfer -r - -f 1090000000 -s 2000000 -a 0 -l 32 -g 30 -p 0 \
 *       | ./s8tou8 \
 *       | ./dump1090 --ifile - --net --interactive \
 *             --asterix-out 127.0.0.1:61021
 *
 * (sox does the same: sox -r 2000000 -c 1 -t sb - -t ub -)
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

int main(void) {
    unsigned char buf[65536];
    size_t n, i;

    while ((n = fread(buf, 1, sizeof buf, stdin)) > 0) {
        for (i = 0; i < n; i++) buf[i] ^= 0x80;
        if (fwrite(buf, 1, n, stdout) != n) {
            perror("s8tou8: write");
            return 1;
        }
    }
    if (ferror(stdin)) {
        perror("s8tou8: read");
        return 1;
    }
    return 0;
}
