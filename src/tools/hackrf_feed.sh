#!/bin/sh
# hackrf_feed.sh -- feed dump1090 from a HackRF One / PortaPack without
# rebuilding anything.
#
# The HackRF streams signed 8-bit I/Q (hackrf_transfer).  Because the
# HackRF is a zero-IF receiver, its DC offset spike sits exactly on the
# tuned frequency, so the LO is tuned OFFSET from 1090 MHz (default
# +500 kHz): the spike then falls beside the ADS-B signal instead of on
# top of it, and iq_shift removes the spike and shifts the signal back
# to baseband before dump1090 reads it from stdin (the same DSP as the
# native input, see iq_dsp.h).
#
# Works with a PortaPack too: switch it to HackRF mode first (run the
# HackRF application on the PortaPack, then replug the USB cable).
#
# Usage:
#   src/tools/hackrf_feed.sh [-- extra dump1090 options...]
#
# Tune the receiver with environment variables, e.g.:
#   LNA=40 VGA=20 AMP=1 src/tools/hackrf_feed.sh
#   OFFSET=0 src/tools/hackrf_feed.sh   # old behaviour: LO exactly on 1090 MHz
#
# LNA    : IF gain  0-40 dB, 8 dB steps   (default 32)
# VGA    : BB gain  0-62 dB, 2 dB steps   (default 30)
# AMP    : front-end amplifier 0 or 1     (default 0)
# FREQ   : centre frequency in Hz         (default 1090000000)
# RATE   : sample rate in Hz               (default 2000000, the HackRF
#                                          minimum and what dump1090 wants)
# OFFSET : LO offset in Hz against the HackRF DC offset spike, 0 disables
#          (default 500000; the LO is tuned to FREQ+OFFSET and iq_shift
#          moves the signal back to FREQ digitally)

LNA=${LNA:-32}
VGA=${VGA:-30}
AMP=${AMP:-0}
FREQ=${FREQ:-1090000000}
RATE=${RATE:-2000000}
OFFSET=${OFFSET:-500000}

DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)

# Locate the built iq_shift / dump1090: an out-of-source CMake build puts
# them into build/ at the top of the source tree; in-source builds (and the
# old in-root make builds) leave them next to this script's parent; the
# last resort is $PATH.
find_bin() {
    for c in "$DIR/../../build/$1" "$DIR/../../$1" "$DIR/$1" "$1"; do
        if [ -x "$c" ]; then
            printf '%s\n' "$c"
            return 0
        fi
    done
    printf '%s\n' "$1"
}
IQ_SHIFT=$(find_bin iq_shift)
DUMP1090=$(find_bin dump1090)

echo "hackrf_feed: HackRF -> iq_shift -> dump1090 (--ifile -)" >&2
echo "  LNA=${LNA} dB  VGA=${VGA} dB  amp=${AMP}  LO=$((FREQ+OFFSET)) Hz" \
     "@ ${RATE} sps" >&2
echo "  offset tuning ${OFFSET} Hz (DC spike kept off the signal," \
     "shifted back digitally)" >&2

hackrf_transfer -r - -f $((FREQ+OFFSET)) -s "$RATE" -a "$AMP" -l "$LNA" -g "$VGA" -p 0 \
    | "$IQ_SHIFT" --rate "$RATE" --shift "$OFFSET" \
    | "$DUMP1090" --ifile - --net "$@"
