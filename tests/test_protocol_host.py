"""Cross-checks the component's C++ protocol code against the independent reference
decoder (tests/reference/pcbms_protocol.py).

* Always: SYNTHETIC frames with obviously fake values, built here with the same
  layouts and sizes as real replies (no data from any real battery is in this repo).
* Optionally: real captures. Set PACE_BLE_CAPTURES to a folder containing
  <session>/notifications.jsonl files (from the capture tool) and every decoded field
  is compared between C++ and reference.

Needs g++ (or $CXX). Run from the repo root: python3 -I -m unittest discover -s tests -t .
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests" / "reference"))
import pcbms_protocol as P  # noqa: E402

HEADER = ROOT / "components" / "pace_ble" / "pace_protocol.h"


def header_requests():
    """Parse the REQUESTS[] byte arrays out of pace_protocol.h."""
    src = HEADER.read_text()
    body = src[src.index("REQUESTS[(size_t) Req::COUNT] = {"):]
    body = body[:body.index("};")]
    out = []
    for cmd, n, bytes_ in re.findall(r"\{(0x[0-9A-Fa-f]{4}), (\d+), \{([^}]*)\}\}", body):
        b = bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", bytes_))
        out.append((int(cmd, 16), int(n), b))
    return out


# ------------------------------------------------------------------ synthetic replies
def frame(cmd: int, data: bytes, rtn: int = 0) -> bytes:
    body = bytes([0x9A, 0, 0]) + cmd.to_bytes(2, "big") + bytes([rtn]) + len(data).to_bytes(2, "big") + data
    return body + P.crc16_modbus(body).to_bytes(2, "big") + b"\x9d"


def k10(c):  # degC -> 0.1 K
    return int(round(c * 10)) + 2730


def u16(v):
    return (v & 0xFFFF).to_bytes(2, "big")


FAKE_CELLS = [3300 + 7 * i for i in range(16)]           # 3300..3405 mV
FAKE_TEMPS = [22.5, 23.0, 23.5, 24.0] + [None] * 12      # 4 sensors, 12 empty slots
FAKE_BALANCE = 0x0000A005                                 # cells 1, 3, 14, 16


def synthetic_stream():
    pv = sum(FAKE_CELLS) // 10                            # x10 mV
    lo, hi = min(FAKE_CELLS), max(FAKE_CELLS)
    basic = (bytes([1]) + u16(-1234) + u16(pv) + u16(5000) + u16(9800) + u16(10000) + bytes([50, 98]) + u16(42)
             + (123456).to_bytes(4, "big") + (120000).to_bytes(4, "big") + u16(pv) + u16(-1234)
             + bytes([4]) + u16(k10(24.0)) + bytes([1]) + u16(k10(22.5)) + u16(k10(30.1)) + u16(k10(19.9))
             + bytes([16]) + u16(hi) + bytes([1]) + u16(lo))
    assert len(basic) == 43
    cells = bytes([1]) + u16(pv) + bytes([16])
    for v, t in zip(FAKE_CELLS, FAKE_TEMPS):
        cells += u16(v) + u16(0 if t is None else k10(t))
    status = bytes([1, 0x01, 0x80, 0x24, 0x06, 0x00]) + FAKE_BALANCE.to_bytes(4, "little") + bytes([0x01, 0x00, 0xFF])
    regs = [0] * 0x4E
    regs[0x08], regs[0x09], regs[0x0A] = 16, 3400, 30
    regs[0x1B], regs[0x1C], regs[0x1D], regs[0x1E] = 10, 3600, 3650, 3400
    regs[0x21], regs[0x22], regs[0x23] = 2800, 2750, 2900
    params = u16(0) + u16(0x4E) + b"".join(u16(r) for r in regs)

    def lp(s):
        return bytes([len(s)]) + s.encode()

    mcu = bytes([0]) + lp("TEST-SW-1.0") + lp("TEST-SW-1.0-000") + lp("TEST-HW-1")
    serial = lp("FAKESERIAL01")
    return [frame(0x0A01, basic), frame(0x0A02, cells), frame(0x0A03, status), frame(0x0000, params),
            frame(0x0001, mcu), frame(0x0002, serial)]


class Frames(unittest.TestCase):
    def test_requests_are_reference_allowlisted_reads(self):
        reqs = header_requests()
        self.assertEqual(len(reqs), 6)
        for cmd, n, b in reqs:
            self.assertEqual(len(b), n)
            self.assertEqual(int.from_bytes(b[3:5], "big"), cmd)
            self.assertFalse(cmd & 0x8000)
            P.assert_allowed(b)  # raises if not byte-identical to an allow-listed read


@unittest.skipUnless(shutil.which(os.environ.get("CXX", "g++")), "no C++ compiler")
class HostDecoders(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.exe = os.path.join(cls.tmp, "decode_dump")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "components"), "-o", cls.exe, str(ROOT / "tests" / "host" / "decode_dump.cpp")],
                       check=True)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def run_cpp(self, chunks):
        out = subprocess.run([self.exe], input="\n".join(c.hex() for c in chunks) + "\n", text=True,
                             capture_output=True, check=True).stdout
        rows = [json.loads(line) for line in out.splitlines()]
        return rows[:-1], rows[-1]

    @staticmethod
    def reference(chunks):
        p = P.FrameParser()
        return {f.cmd: P.decode(f)["decoded"] for c in chunks for f in p.feed(c)}

    def compare(self, cpp, ref):
        """Every field the C++ dump prints must equal the reference decode."""
        by = {r["cmd"]: r for r in cpp}
        if 0x0A01 in by and 0x0A01 in ref:
            b, rb = by[0x0A01], ref[0x0A01]
            self.assertTrue(b["ok"])
            for k, rk in [("pack_voltage", "pack_voltage_V"), ("current", "pack_current_A"),
                          ("total_voltage", "total_voltage_V"), ("remaining", "remaining_Ah"), ("full", "full_Ah"),
                          ("design", "design_Ah"), ("soc", "soc_pct"), ("soh", "soh_pct"), ("cycles", "cycles"),
                          ("mos_temp", "mosfet_temp_C"), ("amb_temp", "ambient_temp_C")]:
                self.assertAlmostEqual(b[k], rb[rk], places=2, msg=k)
            self.assertEqual((b["max_cell_idx"], b["max_cell_mv"]), (rb["max_cell"]["index"], rb["max_cell"]["mV"]))
            self.assertEqual((b["min_cell_idx"], b["min_cell_mv"]), (rb["min_cell"]["index"], rb["min_cell"]["mV"]))
        if 0x0A02 in by and 0x0A02 in ref:
            self.assertTrue(by[0x0A02]["ok"])
            self.assertEqual(by[0x0A02]["cells"], ref[0x0A02]["cells_mV"])
            self.assertEqual(by[0x0A02]["temps"], ref[0x0A02]["temps_C"])
        if 0x0A03 in by and 0x0A03 in ref:
            s, rs = by[0x0A03], ref[0x0A03]
            self.assertEqual(s["balance"], int(rs["balancing_mask"], 16))
            self.assertEqual([i + 1 for i in range(16) if s["balance"] >> i & 1], rs["balancing_cells"])
            self.assertEqual(bool(s["protection"]), any(x != "fully_charged" for x in rs["protection"]))
            self.assertEqual(bool(s["alarm"]), bool(rs["alarm"]))
        if 0x0000 in by and 0x0000 in ref:
            for k in ("0009", "000A", "001B", "001C", "001D", "001E"):
                self.assertEqual(by[0x0000]["r" + k], ref[0x0000]["raw"][k])

    # ---- synthetic
    def test_synthetic_matches_reference(self):
        chunks = synthetic_stream()
        cpp, stats = self.run_cpp(chunks)
        self.assertEqual(stats, {"crc_errors": 0, "framing_errors": 0})
        self.compare(cpp, self.reference(chunks))
        by = {r["cmd"]: r for r in cpp}
        self.assertEqual(by[0x0A02]["cells"], FAKE_CELLS)
        self.assertAlmostEqual(by[0x0A01]["current"], -12.34, places=2)
        self.assertEqual(by[0x0A03]["balance"], FAKE_BALANCE)
        self.assertEqual(by[0x0A03]["protection"], "cell OV")  # fully-charged status bit is not a protection
        self.assertEqual(by[0x0001]["strings"], ["TEST-SW-1.0", "TEST-SW-1.0-000", "TEST-HW-1"])
        self.assertEqual(by[0x0002]["strings"], ["FAKESERIAL01"])

    def test_synthetic_fragmented_20_byte_notifications(self):  # smallest-MTU worst case
        stream = b"".join(synthetic_stream())
        chunks = [stream[i:i + 20] for i in range(0, len(stream), 20)]
        cpp, stats = self.run_cpp(chunks)
        self.assertEqual(stats["crc_errors"], 0)
        self.assertEqual(len(cpp), 6)
        self.compare(cpp, self.reference(chunks))

    def test_corrupted_frame_is_rejected_not_published(self):
        chunks = synthetic_stream()
        bad = bytearray(chunks[1])
        bad[20] ^= 0x01  # one bit inside the cell data
        cpp, stats = self.run_cpp([chunks[0], bytes(bad), chunks[2]])
        self.assertEqual([r["cmd"] for r in cpp], [0x0A01, 0x0A03])
        self.assertGreaterEqual(stats["crc_errors"], 1)

    # ---- optional real captures (kept outside this repo)
    @unittest.skipUnless(os.environ.get("PACE_BLE_CAPTURES"), "set PACE_BLE_CAPTURES to compare real captures")
    def test_real_captures_match_reference(self):
        sessions = sorted(Path(os.environ["PACE_BLE_CAPTURES"]).glob("*/notifications.jsonl"))
        self.assertTrue(sessions, "no */notifications.jsonl found")
        for nf in sessions:
            with self.subTest(session=nf.parent.name):
                chunks = [bytes.fromhex(json.loads(l)["hex"]) for l in nf.read_text().splitlines() if l.strip()]
                cpp, _stats = self.run_cpp(chunks)
                self.compare(cpp, self.reference(chunks))


if __name__ == "__main__":
    unittest.main()
