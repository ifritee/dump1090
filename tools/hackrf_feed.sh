#!/bin/sh
# hackrf_feed.sh -- feed dump1090 from a HackRF One / PortaPack without
# rebuilding anything.
#
# The HackRF streams signed 8-bit I/Q (hackrf_transfer), s8tou8 converts
# it to the unsigned format dump1090 expects, and dump1090 reads the
# samples from stdin.  Works with a PortaPack too: switch it to HackRF
# mode first (run the HackRF application on the PortaPack, then replug
# the USB cable).
#
# Usage:
#   tools/hackrf_feed.sh [-- extra dump1090 options...]
#
# Tune the receiver with environment variables, e.g.:
#   LNA=40 VGA=20 AMP=1 tools/hackrf_feed.sh
#
# LNA  : IF gain  0-40 dB, 8 dB steps   (default 32)
# VGA  : BB gain  0-62 dB, 2 dB steps   (default 30)
# AMP  : front-end amplifier 0 or 1     (default 0)
# FREQ : centre frequency in Hz          (default 1090000000)
# RATE : sample rate in Hz               (default 2000000, the HackRF
#                                        minimum and what dump1090 wants)

LNA=${LNA:-32}
VGA=${VGA:-30}
AMP=${AMP:-0}
FREQ=${FREQ:-1090000000}
RATE=${RATE:-2000000}

DIR=$(dirname "$0")

echo "hackrf_feed: HackRF -> s8tou8 -> dump1090 (--ifile -)" >&2
echo "  LNA=${LNA} dB  VGA=${VGA} dB  amp=${AMP}  ${FREQ} Hz @ ${RATE} sps" >&2

hackrf_transfer -r - -f "$FREQ" -s "$RATE" -a "$AMP" -l "$LNA" -g "$VGA" -p 0 \
    | "$DIR/../s8tou8" \
    | "$DIR/../dump1090" --ifile - --net "$@"
