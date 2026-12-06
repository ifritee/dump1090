#!/usr/bin/env python3
"""adsb_iq_test.py -- end-to-end test of the I/Q sample receive path.

The script synthesizes a 2 Msps 8-bit I/Q capture out of valid DF17
messages for two aircraft (the same messages as asterix_test.py) and
verifies the whole RF-side chain of dump1090:

    samples -> preamble detection -> Mode S decoding -> CRC ->
    CPR position -> ASTERIX Cat 021 on UDP

Exactly this chain is used by a hardware receiver, so the test also
covers the HackRF input (hackrf_rx.c) -- a HackRF delivers the same
2 Msps stream, just as signed 8-bit samples that the code converts
with a +128 offset before they reach the identical callback.

Runs performed:

  1. ./dump1090 --ifile capture.u8       (unsigned file, RTLSDR-style)
  2. cat capture.s8 | ./s8tou8 |
     ./dump1090 --ifile -                 (the hackrf_transfer pipeline;
                                           signed file through stdin)
  3. ./dump1090pp --ifile capture.u8     (C++ wrapper, file input)
  4. ./dump1090 --device-type hackrf      (must fail cleanly: no device
                                           attached to the test machine)
  5. ./dump1090 --device-type bogus       (CLI rejects unknown types)
  6. ./iq_shift --shift 500000 < offset.s8 |
     ./dump1090 --ifile -                 (offset tuning: the LO sits 500 kHz
                                           above the signal like hackrf_rx.c
                                           tunes it by default, the HackRF DC
                                           spike rides the stream; iq_shift
                                           removes the spike and shifts the
                                           signal back -- all messages must
                                           still decode)
  7. ./s8tou8 < offset.s8 |
     ./dump1090 --ifile -                 (the same capture WITHOUT the
                                           correction: the DC spike corrupts
                                           reception -- why offset tuning
                                           needs its digital counterpart)
  8. iq_shift --shift 0 --no-dc           (bit-identical to s8tou8 when the
                                           DSP is disabled)

Usage:
    python3 src/tools/adsb_iq_test.py [--keep]

The built binaries are looked up in the CMake build tree (build/, or the
DUMP1090_BIN_DIR environment variable) and then in $PATH.
"""

import argparse
import math
import os
import random
import shlex
import socket
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from asterix_test import (AC1, AC2, build_aircraft_messages, parse_cat21,
                          collect_udp, find_binary)

DUMP1090 = find_binary("dump1090")
DUMP1090PP = find_binary("dump1090pp")
S8TOU8 = find_binary("s8tou8")
IQ_SHIFT = find_binary("iq_shift")
q = shlex.quote

RATE = 2_000_000        # MODES_DEFAULT_RATE; 1 I/Q pair == 0.5 us.
CENTER = 127            # dump1090 unsigned-sample centre.
AMP = 60                # Pulse amplitude, LSBs above the centre.

# ADS-B preamble: 16 x 0.5us chips, pulses at 0.0 / 1.5 / 2.5 / 3.5 us.
PREAMBLE_CHIPS = [1, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 1]

U8_FILE = "/tmp/adsb_iq_test.u8"
S8_FILE = "/tmp/adsb_iq_test.s8"
ROUNDS = 6             # Message rounds per aircraft.

# Offset-tuning capture (see build_offset_capture): the LO is tuned
# OFF_OFFSET above the signal, exactly what hackrf_rx.c does by default
# (--hackrf-offset / iq_shift undo it digitally).
OFF_S8_FILE = "/tmp/adsb_iq_test_off.s8"
OFF_OFFSET = 500000    # +500 kHz: the --hackrf-offset default.
OFF_AMP = 50           # Pulse amplitude (kept below the DC spike).
DC_I0, DC_Q0 = 64, 18  # DC-offset spike (I/Q channels), with 1/f wander.


def message_chips(msg):
    """0.5 us chip sequence of one Mode S long frame (preamble + PPM)."""
    bits = [(byte >> (7 - i)) & 1 for byte in msg for i in range(8)]
    chips = list(PREAMBLE_CHIPS)
    for bit in bits:
        chips += [1, 0] if bit else [0, 1]   # PPM: 1 -> first half.
    return chips


def build_capture():
    """Write the unsigned and signed variants of the test capture."""
    rng = random.Random(20231206)          # Deterministic noise.
    frames = []
    for ac in (AC1, AC2):
        frames.extend(build_aircraft_messages(ac))

    u8 = bytearray()
    silence_pair = bytes([CENTER, CENTER])
    for _ in range(ROUNDS):
        for msg in frames:
            for chip in message_chips(msg):
                noise = rng.randint(-2, 2)
                i = CENTER + (AMP + rng.randint(-2, 2) if chip else noise)
                q = CENTER + noise
                u8 += bytes([i & 0xFF, q & 0xFF])
            u8 += silence_pair * 800        # 400 us of silence.
        u8 += silence_pair * 20000          # 10 ms between rounds.

    with open(U8_FILE, "wb") as f:
        f.write(u8)
    with open(S8_FILE, "wb") as f:          # HackRF convention: s8 = u8-128.
        f.write(bytes(b ^ 0x80 for b in u8))
    return len(frames) * ROUNDS


def build_offset_capture():
    """Write the offset-tuning variant of the capture (signed only).

    Simulates a HackRF tuned the way hackrf_rx.c tunes it by default:
    the LO sits OFF_OFFSET above the signal, so the ADS-B pulses ride a
    carrier rotating at -OFF_OFFSET, and the zero-IF DC offset spike
    (with a slow 1/f-style wander, like on real hardware) sits at 0 Hz
    -- away from the signal, but on the same stream.
    """
    rng = random.Random(20231206)
    frames = []
    for ac in (AC1, AC2):
        frames.extend(build_aircraft_messages(ac))

    out = bytearray()
    n = 0
    dci, dcq = float(DC_I0), float(DC_Q0)

    def emit(chip):
        nonlocal n, dci, dcq
        if n % 3000 == 0:               # Slow DC wander, 1.5 ms steps.
            dci = max(56.0, min(72.0, dci + rng.uniform(-6, 6)))
            dcq = max(12.0, min(24.0, dcq + rng.uniform(-3, 3)))
        if chip:
            a = OFF_AMP + rng.randint(-2, 2)
            ang = -2.0 * math.pi * OFF_OFFSET * n / RATE
            i = dci + a * math.cos(ang) + rng.randint(-2, 2)
            q = dcq + a * math.sin(ang) + rng.randint(-2, 2)
        else:
            i = dci + rng.randint(-2, 2)
            q = dcq + rng.randint(-2, 2)
        out.extend((max(-128, min(127, int(round(i)))) & 0xFF,
                    max(-128, min(127, int(round(q)))) & 0xFF))
        n += 1

    for _ in range(2000):               # 1 ms of DC-only spike first, so
        emit(0)                         # the blocker settles (like a
                                        # receiver just switched on).
    for _ in range(ROUNDS):
        for msg in frames:
            for chip in message_chips(msg):
                emit(chip)
            for _ in range(800):         # 400 us of silence.
                emit(0)
        for _ in range(20000):           # 10 ms between rounds.
            emit(0)

    with open(OFF_S8_FILE, "wb") as f:
        f.write(out)
    return len(frames) * ROUNDS


def run_and_collect(cmd, listen_port, timeout=30, stdin_file=None):
    """Start dump1090/dump1090pp, collect ASTERIX UDP blocks until it
    exits; return (proc rc, stdout, stderr, list of datagrams)."""
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(("127.0.0.1", listen_port))
    received = []

    stdin = open(stdin_file, "rb") if stdin_file else subprocess.DEVNULL
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, stdin=stdin)
    collector = threading.Thread(
        target=collect_udp, args=(udp, timeout, received), daemon=True)
    collector.start()
    try:
        out, err = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, err = proc.communicate()
    collector.join()
    udp.close()
    if stdin_file:
        stdin.close()
    return proc.returncode, out.decode(errors="replace"), \
        err.decode(errors="replace"), received


def check_records(received, expected_msgs, label, failures):
    def check(cond, what):
        print(("  OK  " if cond else "  FAIL") + " " + what)
        if not cond:
            failures.append(what)

    cat21 = [parse_cat21(data) for _, data in received if data[0] == 21]
    check(len(cat21) == expected_msgs,
          f"{label}: exactly one Cat 021 per message "
          f"({len(cat21)} == {expected_msgs})")

    for ac in (AC1, AC2):
        recs = [r for r in cat21 if r.get("addr") == ac["icao"]]
        check(len(recs) == 6 * ROUNDS, f"{label} {ac['icao']:06X}: "
                                       f"{len(recs)} records")
        pos = [r for r in recs if "lat" in r]
        check(bool(pos), f"{label} {ac['icao']:06X}: position records")
        if pos:
            lat_err = abs(pos[-1]["lat"] - ac["lat"])
            lon_err = abs(pos[-1]["lon"] - ac["lon"])
            check(lat_err < 0.001 and lon_err < 0.001,
                  f"{label} {ac['icao']:06X}: position "
                  f"{pos[-1]['lat']:.5f}/{pos[-1]['lon']:.5f} "
                  f"(err {lat_err:.5f}/{lon_err:.5f})")
        cs = [r for r in recs if "callsign" in r]
        check(bool(cs) and cs[-1]["callsign"].rstrip() == ac["cs"].rstrip(),
              f"{label} {ac['icao']:06X}: callsign "
              f"'{cs[-1]['callsign'] if cs else ''}'")
        fl = [r for r in recs if "fl" in r]
        check(bool(fl) and abs(fl[-1]["fl"] - ac["alt"] / 100.0) < 1.0,
              f"{label} {ac['icao']:06X}: flight level {ac['alt']} ft")
        gv = [r for r in recs if "gs_kt" in r]
        check(bool(gv) and abs(gv[-1]["gs_kt"] - ac["gs"]) < 2
              and abs(gv[-1]["track"] - ac["trk"]) < 0.5,
              f"{label} {ac['icao']:06X}: {gv[-1]['gs_kt']:.0f} kt @ "
              f"{gv[-1]['track']:.0f} deg" if gv else "no ground vector")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep", action="store_true",
                    help="keep the generated I/Q captures in /tmp")
    args = ap.parse_args()

    failures = []
    expected = build_capture()
    print(f"generated {U8_FILE} / {S8_FILE} "
          f"({expected} DF17 frames embedded)")
    build_offset_capture()
    print(f"generated {OFF_S8_FILE} (the same frames on a "
          f"+{OFF_OFFSET // 1000} kHz LO offset, with a DC-offset spike)")

    # ---- run 1: unsigned file ------------------------------------------------
    # (--stats is deliberately NOT used: it suppresses useModesMessage(),
    #  including the ASTERIX output, exactly like in the original dump1090)
    port = 61031
    rc, out, err, recv = run_and_collect(
        [DUMP1090, "--ifile", U8_FILE, "--quiet",
         "--asterix-out", f"127.0.0.1:{port}"], port)
    print(f"\nrun 1: --ifile capture.u8  (rc={rc}, "
          f"{len(recv)} UDP datagrams)")
    check_records(recv, expected, "ifile", failures)

    # ---- run 2: hackrf_transfer-style pipe (signed stdin) --------------------
    port = 61032
    rc, out, err, recv = run_and_collect(
        ["sh", "-c",
         f"{q(S8TOU8)} < {S8_FILE} | {q(DUMP1090)} --ifile - --quiet "
         f"--asterix-out 127.0.0.1:{port}"], port)
    print(f"\nrun 2: s8tou8 < capture.s8 | dump1090 --ifile -  (rc={rc}, "
          f"{len(recv)} UDP datagrams)")
    check_records(recv, expected, "pipe", failures)

    # ---- run 3: C++ wrapper with a file input --------------------------------
    port = 61033
    rc, out, err, recv = run_and_collect(
        [DUMP1090PP, "--ifile", U8_FILE, "--no-net", "10",
         "--asterix-out", f"127.0.0.1:{port}",
         "--net-ri-port", "31001", "--net-ro-port", "31002",
         "--net-sbs-port", "31003", "--net-http-port", "31080"], port)
    print(f"\nrun 3: dump1090pp --ifile capture.u8  (rc={rc})")
    ok = "Cat21=" in out and f"Cat21={expected}" in out
    print(("  OK  " if ok else "  FAIL") +
          f" dump1090pp decoded all messages "
          f"({'Cat21=%d' % expected if 'Cat21=' in out else 'no summary'})")
    if not ok:
        failures.append("dump1090pp file input")
        print("--- dump1090pp stdout ---\n" + out + "\n" + err)

    # ---- run 4: --device-type hackrf without a device ------------------------
    proc = subprocess.run([DUMP1090, "--device-type", "hackrf", "--quiet"],
                          capture_output=True, timeout=20)
    err = proc.stderr.decode(errors="replace")
    ok = proc.returncode == 1 and "HackRF" in err
    print(f"\nrun 4: --device-type hackrf without a device "
          f"(rc={proc.returncode})")
    print(("  OK  " if ok else "  FAIL") + " clean failure, reason on stderr")
    if not ok:
        failures.append("hackrf: clean failure without a device")
        print(err)
    elif err.strip():
        print("  (stderr: " + err.strip().splitlines()[0] + ")")

    # ---- run 5: CLI rejects unknown device types ------------------------------
    proc = subprocess.run([DUMP1090, "--device-type", "bogus"],
                          capture_output=True, timeout=20)
    err = proc.stderr.decode(errors="replace")
    ok = proc.returncode == 1 and "Unknown device type" in err
    print(f"\nrun 5: --device-type bogus  (rc={proc.returncode})")
    print(("  OK  " if ok else "  FAIL") + " rejected by the CLI")
    if not ok:
        failures.append("CLI rejects unknown device type")
        print(err)

    # ---- run 6: offset tuning through iq_shift --------------------------------
    port = 61034
    rc, out, err, recv = run_and_collect(
        ["sh", "-c",
         f"{q(IQ_SHIFT)} --shift 500000 < {OFF_S8_FILE} | "
         f"{q(DUMP1090)} --ifile - --quiet --asterix-out 127.0.0.1:{port}"],
        port)
    print(f"\nrun 6: iq_shift --shift 500000 < offset.s8 | dump1090 --ifile -"
          f"  (rc={rc}, {len(recv)} UDP datagrams)")
    check_records(recv, expected, "offset", failures)

    # ---- run 7: the same capture WITHOUT the correction -----------------------
    port = 61035
    rc, out, err, recv = run_and_collect(
        ["sh", "-c",
         f"{q(S8TOU8)} < {OFF_S8_FILE} | "
         f"{q(DUMP1090)} --ifile - --quiet --asterix-out 127.0.0.1:{port}"],
        port)
    cat21 = sum(1 for _, data in recv if data[0] == 21)
    print(f"\nrun 7: s8tou8 < offset.s8, no correction  (rc={rc}, "
          f"{cat21} Cat 021 of {expected})")
    ok = cat21 < expected
    print(("  OK  " if ok else "  FAIL") +
          " the DC spike corrupts reception without the correction "
          f"({cat21} < {expected}; run 6 decodes all {expected})")
    if not ok:
        failures.append("DC spike corrupts the offset capture")

    # ---- run 8: iq_shift with the DSP disabled is a plain converter ----------
    proc = subprocess.run(
        ["sh", "-c",
         f"{q(S8TOU8)} < {S8_FILE} > /tmp/adsb_iq_test_a.u8 && "
         f"{q(IQ_SHIFT)} --shift 0 --no-dc < {S8_FILE} "
         "> /tmp/adsb_iq_test_b.u8 && "
         "cmp /tmp/adsb_iq_test_a.u8 /tmp/adsb_iq_test_b.u8"],
        capture_output=True, timeout=60)
    print(f"\nrun 8: iq_shift --shift 0 --no-dc == s8tou8  "
          f"(rc={proc.returncode})")
    print(("  OK  " if proc.returncode == 0 else "  FAIL") +
          " bit-identical conversion with the DSP disabled")
    if proc.returncode != 0:
        failures.append("iq_shift plain conversion differs from s8tou8")
        print(proc.stderr.decode(errors="replace"))

    if not args.keep:
        for path in (U8_FILE, S8_FILE, OFF_S8_FILE,
                     "/tmp/adsb_iq_test_a.u8", "/tmp/adsb_iq_test_b.u8"):
            if os.path.exists(path):
                os.unlink(path)

    if failures:
        print(f"\n{len(failures)} CHECK(S) FAILED")
        return 1
    print("\nALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
