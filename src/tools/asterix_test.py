#!/usr/bin/env python3
"""asterix_test.py -- end-to-end test of the dump1090 ASTERIX output.

The script generates valid ADS-B (DF17) Mode S messages for two synthetic
aircraft (position pairs, velocity, identification), feeds them to dump1090
through the raw TCP input (port 30001) and verifies the ASTERIX stream
received on UDP (--asterix-out):

  - Cat 021 v2.1: one record per accepted message, with position (I021/130),
    flight level (145), ground vector (160), vertical rate (155), target
    identification (170), quality indicators (090), time items;
  - Cat 023 v1.2: periodic station + service status records;
  - Cat 247 v1.2: version number announcement.

It also writes a Wireshark-compatible pcap of the ASTERIX UDP stream.

Usage:
    python3 src/tools/asterix_test.py              # full test (runs ./dump1090)
    python3 src/tools/asterix_test.py --feed-only   # only feed TCP port 30001
                                                    # (e.g. for ./dump1090pp)

The dump1090 binary is looked up in the CMake build tree (build/, or the
DUMP1090_BIN_DIR environment variable) and then in $PATH.
"""

import argparse
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time


def find_binary(name):
    """Locate a built binary (CMake builds put it in build/).

    Search order: $DUMP1090_BIN_DIR/name, ./name, build/name and
    ../build/name -- covering runs from the repository root, from the
    build directory and through ctest -- then $PATH.
    """
    candidates = []
    env_dir = os.environ.get("DUMP1090_BIN_DIR")
    if env_dir:
        candidates.append(os.path.join(env_dir, name))
    candidates += [os.path.join(d, name) for d in (".", "build", "../build")]
    for path in candidates:
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return os.path.abspath(path)
    return name    # Not found: let the shell search $PATH.


DUMP1090 = find_binary("dump1090")

# ============================== Mode S crafting ==============================

MSG_BITS = 112
CRC_POLY = (1 << 24) | 0xFFF409  # 25-bit Mode S CRC generator G1


def crc_modes(bits):
    """24-bit CRC of a 112-bit message whose last 24 bits are zero."""
    val = 0
    for b in bits:
        val = (val << 1) | b
    rem = val
    for i in range(MSG_BITS - 1, 23, -1):
        if rem & (1 << i):
            rem ^= CRC_POLY << (i - 24)
    return rem & 0xFFFFFF


class MsgBuilder:
    """Assembles a 112-bit Mode S long message, MSB first."""

    def __init__(self):
        self.bits = [0] * MSG_BITS

    def put(self, first, last, value):
        """Set bits [first..last] (1-based, inclusive) to value."""
        width = last - first + 1
        v = value & ((1 << width) - 1)
        for i in range(width):
            self.bits[first - 1 + i] = (v >> (width - 1 - i)) & 1
        return self

    def finish(self):
        for i in range(24):
            self.bits[MSG_BITS - 24 + i] = 0
        crc = crc_modes(self.bits)
        for i in range(24):
            self.bits[MSG_BITS - 24 + i] = (crc >> (23 - i)) & 1
        val = 0
        for b in self.bits:
            val = (val << 1) | b
        return val.to_bytes(14, "big")

    # ----- DF17 helpers (message bit positions, 1-based) -----

    def df17(self, icao, tc, sub=0):
        self.put(1, 5, 17).put(6, 8, 5)          # DF17, CA=5
        self.put(9, 32, icao)
        self.put(33, 37, tc).put(38, 40, sub)    # ME type + subtype
        return self

    def airborne_position(self, alt_ft, fflag, lat_cpr, lon_cpr):
        """TC 9-18 / 20-22 payload; fflag: 0=even, 1=odd.

        The 12-bit altitude field occupies message bits 41-52:
          bits 41-47 = high 7 bits of the 11-bit number N
          bit  48    = Q (set: 25 ft quantization)
          bits 49-52 = low 4 bits of N
        Altitude = N * 25 - 1000  (as decoded by dump1090's
        decodeAC12Field, which this encoding is written against).
        """
        n = (alt_ft + 1000) // 25
        assert 0 <= n <= 2047
        self.put(41, 47, (n >> 4) & 0x7F)          # N high 7 bits
        self.put(48, 48, 1)                        # Q bit: 25 ft
        self.put(49, 52, n & 0xF)                   # N low 4 bits
        self.put(53, 53, 1)                         # T: UTC synchronized
        self.put(54, 54, fflag)                    # F: 0 even / 1 odd
        self.put(55, 71, lat_cpr & 0x1FFFF)
        self.put(72, 88, lon_cpr & 0x1FFFF)
        return self

    def velocity(self, gs_kt, track_deg, vrate_fpm, nacv=3):
        """TC19 subtype 1 (ground speed) payload."""
        ew = int(round(gs_kt * math.sin(math.radians(track_deg))))
        ns = int(round(gs_kt * math.cos(math.radians(track_deg))))
        self.put(41, 41, 0)                        # S (reserved)
        self.put(42, 44, nacv)                     # NACv
        self.put(45, 45, 0)                        # spare
        self.put(46, 46, 1 if ew < 0 else 0)       # EW sign
        self.put(47, 56, abs(ew) & 0x3FF)
        self.put(57, 57, 1 if ns < 0 else 0)        # NS sign
        self.put(58, 67, abs(ns) & 0x3FF)
        self.put(68, 68, 0)                         # Vr src: 0 = baro
        self.put(69, 69, 1 if vrate_fpm < 0 else 0)
        self.put(70, 78, (abs(vrate_fpm) // 64 + 1) & 0x1FF)
        return self

    def identification(self, callsign):
        """TC4 payload: 8 chars in the ICAO 6-bit alphabet."""
        charset = ("?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? "
                   "???????????????0123456789??????")
        cs = callsign.ljust(8)[:8]
        pos = 41
        for ch in cs:
            self.put(pos, pos + 5, charset.index(ch))
            pos += 6
        return self


# CPR encoding, following DO-260 (and dump1090's decodeCPR).

NL_TABLE = [10.47047130, 14.82817437, 18.18626357, 21.02939493,
            23.54504487, 25.82924707, 27.93898710, 29.91135686,
            31.77209708, 33.53993436, 35.22899598, 36.85025108,
            38.41241892, 39.92256684, 41.38651832, 42.80914012,
            44.19454951, 45.54626723, 46.86733252, 48.16039128,
            49.42776439, 50.67150166, 51.89342469, 53.09516153,
            54.27817472, 55.44378444, 56.59318756, 57.72747354,
            58.84763776, 59.95459277, 61.04917774, 62.13216659,
            63.20427479, 64.26616523, 65.31845310, 66.36171008,
            67.39646774, 68.42322022, 69.44242631, 70.45451075,
            71.45986473, 72.45884545, 73.45177442, 74.43893416,
            75.42056257, 76.39684391, 77.36789461, 78.33374083,
            79.29428225, 80.24923213, 81.19801349, 82.13956981,
            83.07199445, 83.99173563, 84.89166191, 85.75541621,
            86.53536998, 87.00000000]


def cpr_nl(lat):
    lat = abs(lat)
    for i, t in enumerate(NL_TABLE):
        if lat < t:
            return 59 - i
    return 1


def cpr_encode(lat, lon, odd):
    dlat = 360.0 / (59 if odd else 60)
    yz = math.floor(lat / dlat)
    yz_cpr = int((lat - yz * dlat) / dlat * 131072) & 0x1FFFF
    rlat = (yz + yz_cpr / 131072.0) * dlat
    nl = max(cpr_nl(rlat) - (1 if odd else 0), 1)
    dlon = 360.0 / nl
    xz = math.floor(lon / dlon)
    xz_cpr = int((lon - xz * dlon) / dlon * 131072) & 0x1FFFF
    return yz_cpr, xz_cpr


# ---------------------- reference CPR decoder (dump1090) -------------------

def cpr_decode(lat_e, lon_e, lat_o, lon_o):
    dlat0, dlat1 = 360.0 / 60, 360.0 / 59

    def mod(a, b):
        r = a % b
        return r + b if r < 0 else r

    j = math.floor((59 * lat_e - 60 * lat_o) / 131072 + 0.5)
    rlat0 = dlat0 * (mod(j, 60) + lat_e / 131072)
    rlat1 = dlat1 * (mod(j, 59) + lat_o / 131072)
    if rlat0 >= 270:
        rlat0 -= 360
    if rlat1 >= 270:
        rlat1 -= 360
    if cpr_nl(rlat0) != cpr_nl(rlat1):
        return None
    if rlat0 >= 270 or rlat1 >= 270:
        return None
    ni = cpr_nl(rlat0)
    m = math.floor((lon_e * (ni - 1) - lon_o * ni) / 131072 + 0.5)
    lon = (360.0 / ni) * (mod(m, ni) + lon_e / 131072)
    if lon > 180:
        lon -= 360
    return rlat0, lon


# ============================== ASTERIX parsing ==============================

AIS = "?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? ???????????????0123456789??????"


def getbits(data, first, last):
    v = 0
    for b in range(first, last + 1):
        v = (v << 1) | ((data[(b - 1) // 8] >> (7 - ((b - 1) % 8))) & 1)
    return v


def parse_cat21(block):
    """Parse one Cat 021 v2.1 block (one record) into a dict of fields."""
    assert block[0] == 21, "not a Cat 021 block"
    total = (block[1] << 8) | block[2]
    assert total == len(block), "length mismatch"

    n_fspec = 0
    while 3 + n_fspec < total:
        b = block[3 + n_fspec]
        n_fspec += 1
        if not (b & 1):
            break

    out = {}
    p = 3 + n_fspec
    frn = 0
    for f in range(n_fspec):
        b = block[3 + f]
        for k in range(7):
            frn += 1
            if not (b & (0x80 >> k)):
                continue
            if frn == 1:      # I021/010
                out["sac"], out["sic"] = block[p], block[p + 1]
                p += 2
            elif frn == 2:    # I021/040 TRD (1 byte in our encoder)
                p += 1
            elif frn in (5, 8, 12, 14, 28):  # times, 24 bits
                out[f"time_{frn}"] = getbits(block, 8 * p + 1, 8 * p + 24)
                p += 3
            elif frn == 6:     # I021/130 position
                lat = getbits(block, 8 * p + 1, 8 * p + 24)
                lon = getbits(block, 8 * p + 25, 8 * p + 48)
                if lat & 0x800000:
                    lat -= 1 << 24
                if lon & 0x800000:
                    lon -= 1 << 24
                out["lat"] = lat * 180.0 / 8388608.0
                out["lon"] = lon * 180.0 / 8388608.0
                p += 6
            elif frn == 11:    # I021/080 target address
                out["addr"] = block[p] << 16 | block[p + 1] << 8 | block[p + 2]
                p += 3
            elif frn == 16:    # I021/140 geometric height
                v = block[p] << 8 | block[p + 1]
                if v & 0x8000:
                    v -= 1 << 16
                out["geo_ft"] = v * 6.25
                p += 2
            elif frn == 17:    # I021/090 quality indicators
                out["nacv"] = (block[p] >> 5) & 7
                out["nic"] = (block[p] >> 1) & 15
                p += 1
            elif frn == 21:    # I021/145 flight level
                v = block[p] << 8 | block[p + 1]
                if v & 0x8000:
                    v -= 1 << 16
                out["fl"] = v * 0.25
                p += 2
            elif frn in (24, 25):  # I021/155 or /157 vertical rate
                v = ((block[p] & 0x7F) << 8) | block[p + 1]
                if v & 0x4000:
                    v -= 1 << 15
                out["vr" + ("_geo" if frn == 25 else "_baro")] = v * 6.25
                p += 2
            elif frn == 26:    # I021/160 ground vector
                gs = ((block[p] & 0x7F) << 8) | block[p + 1]
                ta = block[p + 2] << 8 | block[p + 3]
                out["gs_kt"] = gs * 3600.0 / 16384.0
                out["track"] = ta * 360.0 / 65536.0
                p += 4
            elif frn == 29:    # I021/170 target identification
                v = int.from_bytes(block[p:p + 6], "big")
                p += 6
                cs = ""
                for j in range(8):
                    cs += AIS[(v >> (42 - 6 * j)) & 0x3F]
                out["callsign"] = cs
            else:
                raise AssertionError(f"unexpected FRN {frn} in Cat 021 block")
    assert p == total, f"trailing bytes in Cat 021 record ({p} != {total})"
    return out


def parse_cat247(block):
    assert block[0] == 247
    total = (block[1] << 8) | block[2]
    assert total == len(block)
    fspec = block[3]
    assert fspec == 0xF0, f"unexpected Cat 247 FSPEC {fspec:#x}"
    p = 4
    out = {"sac": block[p], "sic": block[p + 1]}
    p += 2
    out["service"] = block[p]
    p += 1
    out["tod"] = int.from_bytes(block[p:p + 3], "big")
    p += 3
    rep = block[p]
    p += 1
    out["versions"] = []
    for _ in range(rep):
        out["versions"].append((block[p], block[p + 1], block[p + 2]))
        p += 3
    assert p == total
    return out


def parse_cat23(block):
    assert block[0] == 23
    total = (block[1] << 8) | block[2]
    assert total == len(block)
    n_fspec = 1
    if block[3] & 1:
        n_fspec = 2
    p = 3 + n_fspec
    out = {"fspec": block[3:3 + n_fspec].hex()}
    frn = 0
    for f in range(n_fspec):
        b = block[3 + f]
        for k in range(7):
            frn += 1
            if not (b & (0x80 >> k)):
                continue
            if frn == 1:     # 010
                out["sac"], out["sic"] = block[p], block[p + 1]
                p += 2
            elif frn == 2:   # 000 report type
                out["report_type"] = block[p]
                p += 1
            elif frn == 3:   # 015
                out["service"] = (block[p] >> 4, block[p] & 15)
                p += 1
            elif frn == 4:   # 070 time of day
                out["tod"] = int.from_bytes(block[p:p + 3], "big")
                p += 3
            elif frn == 5:   # 100 station status
                out["gss"] = block[p]
                assert block[p] & 1 == 1, \
                    "I023/100: first byte must have FX=1 (second part present)"
                out["gssp"] = block[p + 1] >> 1
                assert block[p + 1] & 1 == 0, \
                    "I023/100: second byte must have FX=0 (no further extension)"
                p += 2
            elif frn == 6:   # 101 service configuration
                assert block[p + 1] & 1 == 0, \
                    "I023/101: second byte must have FX=0"
                p += 2
            elif frn == 8:   # 110 service status
                assert block[p] & 1 == 0, \
                    "I023/110: byte must have FX=0"
                out["stat"] = (block[p] >> 1) & 7
                p += 1
            else:
                raise AssertionError(f"unexpected FRN {frn} in Cat 023")
    assert p == total
    return out


# ================================== pcap ====================================

def ip_udp_packet(payload, src="192.168.99.1", dst="192.168.99.10",
                  sport=4242, dport=61021):
    udp = struct.pack("!HHHH", sport, dport, 8 + len(payload), 0) + payload
    total = 20 + len(udp)

    def cksum(data):
        if len(data) % 2:
            data += b"\0"
        s = 0
        for i in range(0, len(data), 2):
            s += (data[i] << 8) | data[i + 1]
        while s >> 16:
            s = (s & 0xFFFF) + (s >> 16)
        return (~s) & 0xFFFF

    hdr = struct.pack("!BBHHHBBH4s4s", 0x45, 0, total, 0, 0, 64, 17, 0,
                      socket.inet_aton(src), socket.inet_aton(dst))
    ip = hdr[:10] + struct.pack("!H", cksum(hdr)) + hdr[12:] + udp
    return ip


def write_pcap(path, packets):
    with open(path, "wb") as f:
        f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 101))
        now = time.time()
        for i, pkt in enumerate(packets):
            ts = now - (len(packets) - i) * 0.05
            f.write(struct.pack("<IIII", int(ts), int((ts % 1) * 1e6),
                                len(pkt), len(pkt)))
            f.write(pkt)


# ================================= the test =================================

AC1 = {"icao": 0xA1B2C3, "lat": 55.75, "lon": 37.6167, "alt": 10000,
       "gs": 450, "trk": 90, "vr": 640, "geo": 10500,
       "cs": "AFL1234 "}
AC2 = {"icao": 0x4D5E6F, "lat": 55.80, "lon": 37.70, "alt": 30000,
       "gs": 250, "trk": 270, "vr": -1280, "geo": 30500,
       "cs": "UTR9999 "}


def build_aircraft_messages(ac):
    """One round of messages per aircraft, in feed order."""
    lat_e, lon_e = cpr_encode(ac["lat"], ac["lon"], odd=False)
    lat_o, lon_o = cpr_encode(ac["lat"], ac["lon"], odd=True)
    g_e, gl_e = cpr_encode(ac["lat"], ac["lon"], odd=False)
    g_o, gl_o = cpr_encode(ac["lat"], ac["lon"], odd=True)

    msgs = []
    # baro position pair (TC 11)
    msgs.append(MsgBuilder().df17(ac["icao"], 11).airborne_position(
        ac["alt"], 0, lat_e, lon_e).finish())
    msgs.append(MsgBuilder().df17(ac["icao"], 11).airborne_position(
        ac["alt"], 1, lat_o, lon_o).finish())
    # velocity (TC 19 sub 1)
    msgs.append(MsgBuilder().df17(ac["icao"], 19, 1).velocity(
        ac["gs"], ac["trk"], ac["vr"]).finish())
    # identification (TC 4)
    msgs.append(MsgBuilder().df17(ac["icao"], 4).identification(
        ac["cs"]).finish())
    # GNSS-height position pair (TC 21)
    msgs.append(MsgBuilder().df17(ac["icao"], 21).airborne_position(
        ac["geo"], 0, g_e, gl_e).finish())
    msgs.append(MsgBuilder().df17(ac["icao"], 21).airborne_position(
        ac["geo"], 1, g_o, gl_o).finish())
    return msgs


def feed_rounds(rounds=2, host="127.0.0.1", port=30001, delay=0.08):
    messages = []
    for ac in (AC1, AC2):
        messages.extend(build_aircraft_messages(ac))
    expected = len(messages) * rounds

    sock = socket.create_connection((host, port), timeout=5)
    t0 = time.time()
    for r in range(rounds):
        for m in messages:
            sock.sendall(("*" + m.hex().upper() + ";\n").encode())
            time.sleep(delay)
    sock.close()
    return expected, t0


def collect_udp(sock, seconds, sink):
    sock.settimeout(0.5)
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            continue
        sink.append((time.time(), data))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feed-only", action="store_true",
                    help="only feed messages to TCP 30001, no checks")
    ap.add_argument("--rounds", type=int, default=2)
    ap.add_argument("--listen", type=int, default=61021)
    ap.add_argument("--capture", default="/tmp/asterix_capture.pcap")
    args = ap.parse_args()

    if args.feed_only:
        n, _ = feed_rounds(args.rounds)
        print(f"fed {n} Mode S messages to TCP 127.0.0.1:30001")
        return 0

    # Sanity-check the CPR encoder against the reference decoder.
    for ac in (AC1, AC2):
        le, lo_ = cpr_encode(ac["lat"], ac["lon"], False)
        oe, oo = cpr_encode(ac["lat"], ac["lon"], True)
        dec = cpr_decode(le, lo_, oe, oo)
        assert dec is not None, "CPR zone mismatch in test data"
        assert abs(dec[0] - ac["lat"]) < 0.001 and abs(
            dec[1] - ac["lon"]) < 0.001, f"CPR self-check failed: {dec}"

    # Bind the UDP listener BEFORE starting dump1090: blocks sent while
    # nobody is listening would be lost.
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("127.0.0.1", args.listen))

    dump_proc = subprocess.Popen(
        [DUMP1090, "--net-only", "--quiet",
         "--asterix-out", f"127.0.0.1:{args.listen}",
         "--asterix-sac", "0", "--asterix-sic", "1",
         "--asterix-cat23", "1", "--asterix-cat247", "2"],
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        time.sleep(0.7)  # let the TCP servers come up

        received = []
        collector = threading.Thread(
            target=collect_udp, args=(udp_sock, 6.0, received), daemon=True)
        collector.start()
        time.sleep(0.2)  # make sure the socket is bound before feeding

        expected, t_feed = feed_rounds(args.rounds)
        collector.join()
        udp_sock.close()

        # ---- classify blocks ----
        blocks = {"cat21": [], "cat23": [], "cat247": []}
        for ts, data in received:
            cat = data[0]
            key = f"cat{cat}"
            if key in blocks:
                blocks[key].append((ts, data))
        print(f"received: {len(received)} UDP datagrams "
              f"(Cat21={len(blocks['cat21'])}, Cat23={len(blocks['cat23'])}, "
              f"Cat247={len(blocks['cat247'])})")

        # ---- checks ----
        failures = []

        def check(cond, what):
            print(("  OK  " if cond else "  FAIL") + " " + what)
            if not cond:
                failures.append(what)

        # Cat 247
        check(len(blocks["cat247"]) >= 2, "Cat 247: at least 2 announces")
        if blocks["cat247"]:
            v = parse_cat247(blocks["cat247"][0][1])
            check(v["sac"] == 0 and v["sic"] == 1, "Cat 247: SAC/SIC = 0/1")
            check(v["versions"] == [(21, 2, 1), (23, 1, 2), (247, 1, 2)],
                  f"Cat 247: versions = {v['versions']}")

        # Cat 23
        check(len(blocks["cat23"]) >= 4, "Cat 23: periodic reports received")
        if blocks["cat23"]:
            r1 = parse_cat23(blocks["cat23"][0][1])
            check(r1["report_type"] == 1, "Cat 23: station status (type 1)")
            check(r1["sac"] == 0 and r1["sic"] == 1, "Cat 23: SAC/SIC")
            check(r1.get("gssp") == 1, "Cat 23: GSSP = 1 s period")
            svc = [parse_cat23(b) for _, b in blocks["cat23"]]
            check(any(r["report_type"] == 2 and r.get("stat") == 4
                      for r in svc),
                  "Cat 23: service status (type 2, Normal)")

        # Cat 21
        check(len(blocks["cat21"]) == expected,
              f"Cat 21: exactly one record per message "
              f"({len(blocks['cat21'])} == {expected})")

        recs = [parse_cat21(b) for _, b in blocks["cat21"]]
        for ac in (AC1, AC2):
            rs = [r for r in recs if r.get("addr") == ac["icao"]]
            check(len(rs) == 6 * args.rounds,
                  f"{ac['icao']:06X}: {len(rs)} records")

            pos = [r for r in rs if "lat" in r]
            check(pos, f"{ac['icao']:06X}: position records present")
            if pos:
                lat_err = abs(pos[-1]["lat"] - ac["lat"])
                lon_err = abs(pos[-1]["lon"] - ac["lon"])
                check(lat_err < 0.001 and lon_err < 0.001,
                      f"{ac['icao']:06X}: position {pos[-1]['lat']:.5f}/"
                      f"{pos[-1]['lon']:.5f} "
                      f"(err {lat_err:.5f}/{lon_err:.5f})")
                check("time_28" in pos[-1] and "time_5" in pos[-1],
                      f"{ac['icao']:06X}: position record has time items")

            fl = [r for r in rs if "fl" in r]
            check(fl and all(abs(r["fl"] - ac["alt"] / 100.0) < 1.0
                             for r in fl),
                  f"{ac['icao']:06X}: flight level {ac['alt']} ft")

            gv = [r for r in rs if "gs_kt" in r]
            check(gv, f"{ac['icao']:06X}: ground vector records present")
            if gv:
                gs_err = abs(gv[0]["gs_kt"] - ac["gs"])
                trk_err = abs(gv[0]["track"] - ac["trk"])
                check(gs_err < 2 and trk_err < 0.5,
                      f"{ac['icao']:06X}: {gv[0]['gs_kt']:.1f} kt @ "
                      f"{gv[0]['track']:.1f} deg")
                check(abs(gv[0]["vr_baro"] - ac["vr"]) < 8,
                      f"{ac['icao']:06X}: vertical rate "
                      f"{gv[0]['vr_baro']:+.0f} ft/min")
                check(gv[0].get("nacv", 0) == 3,
                      f"{ac['icao']:06X}: NACv = 3 in quality indicators")

            cs = [r for r in rs if "callsign" in r]
            check(cs and cs[-1]["callsign"] == ac["cs"].rstrip().ljust(8) or
                  cs and cs[-1]["callsign"] == ac["cs"],
                  f"{ac['icao']:06X}: callsign '{cs[0]['callsign'] if cs else ''}'")

            geo = [r for r in rs if "geo_ft" in r]
            check(geo and all(abs(r["geo_ft"] - ac["geo"]) < 7
                              for r in geo),
                  f"{ac['icao']:06X}: geometric height {ac['geo']} ft")

            check(all(r.get("sac") == 0 and r.get("sic") == 1 for r in rs),
                  f"{ac['icao']:06X}: SAC/SIC in every Cat 21 record")

        if failures:
            print(f"\n{len(failures)} CHECK(S) FAILED")
            return 1
        print("\nALL CHECKS PASSED")

        write_pcap(args.capture,
                   [ip_udp_packet(d) for _, d in received])
        print(f"pcap capture saved to {args.capture} "
              f"({len(received)} packets, open with Wireshark)")
        return 0
    finally:
        dump_proc.terminate()
        try:
            dump_proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            dump_proc.kill()
        err = dump_proc.stderr.read().decode(errors="replace")
        if err.strip():
            print("--- dump1090 stderr ---")
            print(err.strip())


if __name__ == "__main__":
    sys.exit(main())
