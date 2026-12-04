# Reference decoder from the read-only capture tool (same author), kept as an independent
# implementation for cross-checking the C++ code. MIT, see ../../LICENSE.
"""PeiCheng / PACEEX BMS BLE protocol: framing, read allow-list and decoders.

Pure Python, no third-party imports, no I/O. See the README for the field
map and the evidence label of every field (FROM CODE / GUESS / CONFIRMED).

SAFETY: this module can only build frames from READ_REQUESTS. assert_allowed()
re-checks every outgoing frame against the precomputed set of exact allowed frames
and is called by the transport immediately before writing.
"""
from __future__ import annotations

from dataclasses import dataclass, field

HEAD = 0x9A
TAIL = 0x9D
MIN_FRAME = 11  # head src dst cmd(2) rtn len(2) crc(2) tail
MAX_PAYLOAD = 512  # sanity bound (largest expected reply: 0x4E params = 160 B, 2-pack 0A04 = 202 B)

SERVICE_UUID = "0000fff0-0000-1000-8000-00805f9b34fb"
NOTIFY_UUID = "0000fff1-0000-1000-8000-00805f9b34fb"
WRITE_UUID = "0000fff2-0000-1000-8000-00805f9b34fb"
INFO_UUID = "0000fff3-0000-1000-8000-00805f9b34fb"  # GATT read only. NEVER write (BLE OTA channel).

WRITE_BIT = 0x8000


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def _build(cmd: int, payload: bytes = b"") -> bytes:
    """Internal frame builder. Not exported; use request()."""
    if cmd & WRITE_BIT:
        raise ValueError("write bit set")
    body = bytes([HEAD, 0x00, 0x00]) + cmd.to_bytes(2, "big") + b"\x00" + len(payload).to_bytes(2, "big") + payload
    return body + crc16_modbus(body).to_bytes(2, "big") + bytes([TAIL])


# ---------------------------------------------------------------------------
# Read allow-list. Only the commands the vendor app itself sends as reads
# (PROTOCOL.md section 3). Tier 1 = needed for the ESPHome component.
# ---------------------------------------------------------------------------
PACK1 = b"\x01\x01"  # start pack 1, count 1

READ_REQUESTS: dict[str, tuple[int, int, bytes]] = {
    # name: (tier, cmd, payload)
    "summary_0A00": (1, 0x0A00, b""),
    "pack_basic_0A01": (1, 0x0A01, PACK1),
    "cells_0A02": (1, 0x0A02, PACK1),
    "status_0A03": (1, 0x0A03, PACK1),
    "product_0A04": (1, 0x0A04, PACK1),
    "params_0000_004D": (1, 0x0000, bytes.fromhex("0000004E")),
    "params_0000_0026": (1, 0x0000, bytes.fromhex("00000027")),  # fallback halves if the
    "params_0027_004D": (1, 0x0000, bytes.fromhex("00270027")),  # full read times out
    "function_codes_000B": (1, 0x000B, b""),
    "static_equalization_080A": (1, 0x080A, b""),
    "serial_0002": (1, 0x0002, b""),  # CONFIRMED: length-prefixed ASCII = label / advert serial
    "mcu_info_0001": (2, 0x0001, b""),
    "bms_product_0004": (2, 0x0004, b""),
    "pack_product_0005": (2, 0x0005, b""),
    "clock_0007": (2, 0x0007, b""),
    "inverter_protocols_000C": (2, 0x000C, b""),
    "inverter_protocol_000D": (2, 0x000D, b""),
    "lease_time_000E": (2, 0x000E, b""),
    "lease_state_000F": (2, 0x000F, b""),
    "charge_fet_0800": (2, 0x0800, b""),
    "discharge_fet_0801": (2, 0x0801, b""),
    "alarm_out_0802": (2, 0x0802, b""),
    "current_limit_0803": (2, 0x0803, b""),
    "heater_0808": (2, 0x0808, b""),
    "standby_sleep_0809": (2, 0x0809, b""),
    "calibration_F101_F108": (2, 0x0000, bytes.fromhex("F1010008")),
}
# CONFIRMED on the test battery: no reply at all, 3 tries each,
# while every other request was answered. Sent once, without retries.
OPTIONAL = frozenset({"product_0A04", "function_codes_000B", "lease_time_000E", "lease_state_000F"})

HISTORY_MAX = 999  # 0006 history reads: index 1..HISTORY_MAX, plus HISTORY_LATEST
# FROM CODE LiShiFragment.initData -> readHistoryCount(65535): the app first sends index
# 0xFFFF (reply's record number = number of records shown), then 1..N via
# readHistoryCount/updateLiShiData. The app never sends index 0, so neither do we.
HISTORY_LATEST = 0xFFFF

# Commands that must never be sent. Used only by tests and by assert_allowed() as a
# belt-and-braces check; the allow-list above is the real control.
FORBIDDEN_CMDS = frozenset(
    {0x0806, 0x0804, 0x0805, 0x1A00, 0x1A01, 0x1A03, 0x1A04, 0x1A05, 0x1A06, 0x1A07, 0x1AFF,
     0xF000, 0xF001, 0x0008, 0x0009, 0x000A}
)
ALLOWED_PARAM_RANGES = ((0x0000, 0x004D), (0xF101, 0xF108))

_ALLOWED_FRAMES: frozenset[bytes] = frozenset(
    [_build(c, p) for (_t, c, p) in READ_REQUESTS.values()]
    + [_build(0x0006, i.to_bytes(2, "big")) for i in [HISTORY_LATEST, *range(1, HISTORY_MAX + 1)]]
)


class NotAllowed(Exception):
    pass


def request(name: str) -> bytes:
    _tier, cmd, payload = READ_REQUESTS[name]
    frame = _build(cmd, payload)
    assert_allowed(frame)
    return frame


def history_request(index: int) -> bytes:
    if not (index == HISTORY_LATEST or 1 <= index <= HISTORY_MAX):
        raise NotAllowed(f"history index {index} out of range")
    frame = _build(0x0006, index.to_bytes(2, "big"))
    assert_allowed(frame)
    return frame


def assert_allowed(frame: bytes) -> None:
    """Raise NotAllowed unless `frame` is byte-for-byte one of the allowed read frames."""
    if not isinstance(frame, (bytes, bytearray)):
        raise NotAllowed("not bytes")
    frame = bytes(frame)
    if frame not in _ALLOWED_FRAMES:
        raise NotAllowed(f"frame not in read allow-list: {frame.hex(' ')}")
    cmd = int.from_bytes(frame[3:5], "big")
    if cmd & WRITE_BIT or cmd in FORBIDDEN_CMDS:  # cannot happen if the set is right
        raise NotAllowed(f"forbidden command {cmd:04X}")
    if cmd == 0x0000:
        start, count = int.from_bytes(frame[8:10], "big"), int.from_bytes(frame[10:12], "big")
        if not any(lo <= start and start + count - 1 <= hi for lo, hi in ALLOWED_PARAM_RANGES):
            raise NotAllowed("parameter range outside allow-list")


def tier_plan(tier: int) -> list[str]:
    names = [n for n, (t, _c, _p) in READ_REQUESTS.items() if t <= tier]
    return [n for n in names if n not in ("params_0000_0026", "params_0027_004D")]


# ---------------------------------------------------------------------------
# Reply parsing
# ---------------------------------------------------------------------------
@dataclass
class Frame:
    src: int
    dst: int
    cmd: int  # including bit 15 as received
    rtn: int
    data: bytes
    raw: bytes

    @property
    def is_write_reply(self) -> bool:
        return bool(self.cmd & WRITE_BIT)

    @property
    def base_cmd(self) -> int:
        return self.cmd & ~WRITE_BIT


RTN_TEXT = {0: "ok", 1: "invalid command", 2: "CRC16 error", 3: "hardware version operation",
            4: "backup upgrade unsupported", 5: "upgrade length error",
            6: "upgrade packet checksum error", 9: "operation/write error"}


@dataclass
class FrameParser:
    """Reassembles frames from arbitrary notification chunks (like the vendor app).

    0x9A / 0x9D are not escaped and can occur inside data and CRC, so frames are
    delimited by the length field and validated by tail + CRC; on failure one byte
    is dropped and the search restarts.
    """

    buf: bytearray = field(default_factory=bytearray)
    errors: list[str] = field(default_factory=list)

    def feed(self, chunk: bytes) -> list[Frame]:
        self.buf += chunk
        out: list[Frame] = []
        while True:
            start = self.buf.find(bytes([HEAD]))
            if start < 0:
                if self.buf:
                    self.errors.append(f"discarded {len(self.buf)} bytes without head")
                self.buf.clear()
                return out
            if start:
                self.errors.append(f"skipped {start} bytes before head")
                del self.buf[:start]
            if len(self.buf) < MIN_FRAME:
                return out
            length = int.from_bytes(self.buf[6:8], "big")
            if length > MAX_PAYLOAD:
                self.errors.append(f"implausible length {length}")
                del self.buf[:1]
                continue
            total = length + MIN_FRAME
            if len(self.buf) < total:
                # A noise 0x9A can claim a long length and stall us. If a complete,
                # CRC-valid frame already starts at a later 0x9A, skip to it.
                nxt = self._later_valid_frame()
                if nxt is None:
                    return out
                self.errors.append(f"skipped {nxt} bytes (stalled candidate)")
                del self.buf[:nxt]
                continue
            cand = bytes(self.buf[:total])
            if cand[-1] != TAIL:
                self.errors.append("bad tail")
                del self.buf[:1]
                continue
            if crc16_modbus(cand[:-3]) != int.from_bytes(cand[-3:-1], "big"):
                self.errors.append(f"bad CRC: {cand.hex(' ')}")
                del self.buf[:1]
                continue
            out.append(Frame(cand[1], cand[2], int.from_bytes(cand[3:5], "big"), cand[5], cand[8:-3], cand))
            del self.buf[:total]

    def reset(self) -> None:
        if self.buf:
            self.errors.append(f"reset dropped {len(self.buf)} buffered bytes")
        self.buf.clear()

    def _later_valid_frame(self) -> int | None:
        i = 1
        while (i := self.buf.find(bytes([HEAD]), i)) >= 0:
            if i + MIN_FRAME <= len(self.buf):
                total = int.from_bytes(self.buf[i + 6:i + 8], "big") + MIN_FRAME
                cand = bytes(self.buf[i:i + total])
                if (len(cand) == total and cand[-1] == TAIL
                        and crc16_modbus(cand[:-3]) == int.from_bytes(cand[-3:-1], "big")):
                    return i
            i += 1
        return None


# ---------------------------------------------------------------------------
# Decoders (return plain dicts; None = not present / not decodable)
# ---------------------------------------------------------------------------
def _u(b: bytes, o: int, n: int) -> int:
    return int.from_bytes(b[o:o + n], "big")


def _s(b: bytes, o: int, n: int) -> int:
    return int.from_bytes(b[o:o + n], "big", signed=True)


def kelvin10_to_c(raw: int) -> float | None:
    return None if raw == 0 else round((raw - 2730) / 10.0, 1)


def _ascii(b: bytes) -> str:
    return b.split(b"\x00", 1)[0].decode("ascii", "replace").strip()


def bits(byte: int, names: list[str]) -> list[str]:
    return [n for i, n in enumerate(names) if n and byte >> i & 1]


PROTECT1 = ["cell_ov", "cell_uv", "pack_ov", "pack_uv", "charge_oc", "discharge_oc", "short_circuit", "charger_high_voltage"]
PROTECT2 = ["charge_ot", "discharge_ot", "charge_ut", "discharge_ut", "mosfet_ot", "ambient_ot", "ambient_ut", "fully_charged"]
INDICATOR = ["current_limit_active", "charge_fet_on", "discharge_fet_on", "pack_power_supply", "charger_reversed", "ac_in", "shut_down", "heater_on"]
CONTROL = ["buzzer", "cfet_function", "dfet_function", "current_limit_gear_low", "charge_current_limit_OFF(inverted)", "led_alarm_OFF(inverted)", "", "test_mode"]
FAULT = ["charge_mosfet", "discharge_mosfet", "temperature_sensor", "bit3_unknown(label_reuse)", "cell", "sampling_chip", "current_limiter", "heater"]
ALARM1 = ["cell_ov", "cell_uv", "pack_ov", "pack_uv", "charge_oc", "discharge_oc", "parallel_address_conflict", ""]
ALARM2 = ["charge_ot", "discharge_ot", "charge_ut", "discharge_ut", "ambient_ot", "ambient_ut", "mosfet_ot", "low_soc"]
CERT = ["pack_voltage", "temperature_difference", "current_shunt", "disconnector_state", "disconnector", "master_slave_lost", "battery_locked", "low_soc"]


def decode_0a00(d: bytes) -> dict:
    if len(d) < 51:
        return {"error": f"short payload {len(d)}"}
    return {
        "pack_count": d[0],
        "current_A": _s(d, 1, 4) / 100, "voltage_V": _u(d, 5, 4) / 100,
        "remaining_Ah": _u(d, 9, 4) / 100, "full_Ah": _u(d, 13, 4) / 100, "design_Ah": _u(d, 17, 4) / 100,
        "soc_pct": d[21], "soh_pct": d[22], "cycles": _u(d, 23, 4),
        "cum_charge_raw": _u(d, 27, 4), "cum_discharge_raw": _u(d, 31, 4),
        "max_cell": {"pack": d[35], "index": d[36], "mV": _u(d, 37, 2)},
        "min_cell": {"pack": d[39], "index": d[40], "mV": _u(d, 41, 2)},
        "max_temp": {"pack": d[43], "index": d[44], "C": kelvin10_to_c(_u(d, 45, 2))},
        "min_temp": {"pack": d[47], "index": d[48], "C": kelvin10_to_c(_u(d, 49, 2))},
        "extra_bytes": d[51:].hex(),
    }


def decode_0a01(d: bytes) -> dict:
    n = len(d)
    layout = {43: "base43", 55: "ext55", 61: "ext61"}.get(n)
    if layout is None:
        return {"error": f"unexpected record length {n} (multi-pack or new layout)", "raw": d.hex()}
    hi = lambda o: _u(d, o, 2) << 16  # noqa: E731
    r = {
        "layout": layout, "record_id": d[0],
        "pack_current_A": _s(d, 1, 2) / 100, "pack_voltage_V": _u(d, 3, 2) / 100,
        "remaining_Ah": _u(d, 5, 2) / 100, "full_Ah": _u(d, 7, 2) / 100, "design_Ah": _u(d, 9, 2) / 100,
        "soc_pct": d[11], "soh_pct": d[12], "cycles": _u(d, 13, 2),
        "cum_charge_raw": _u(d, 15, 4), "cum_discharge_raw": _u(d, 19, 4),
        "total_voltage_V": _u(d, 23, 2) / 100, "current_A": _s(d, 25, 2) / 100,
        "max_temp": {"index": d[27], "C": kelvin10_to_c(_u(d, 28, 2))},
        "min_temp": {"index": d[30], "C": kelvin10_to_c(_u(d, 31, 2))},
        "mosfet_temp_C": kelvin10_to_c(_u(d, 33, 2)), "ambient_temp_C": kelvin10_to_c(_u(d, 35, 2)),
        "max_cell": {"index": d[37], "mV": _u(d, 38, 2)},
        "min_cell": {"index": d[40], "mV": _u(d, 41, 2)},
    }
    if n >= 55:
        r["pack_current_A"] = _s(d, 43, 4) / 100
        r["pack_voltage_V"] = (hi(47) | _u(d, 3, 2)) / 100
        r["remaining_Ah"] = (hi(49) | _u(d, 5, 2)) / 100
        r["full_Ah"] = (hi(51) | _u(d, 7, 2)) / 100
        r["design_Ah"] = (hi(53) | _u(d, 9, 2)) / 100
    if n == 61:
        ext = _s(d, 55, 4)
        if ext:
            r["current_A"] = ext / 100
        r["total_voltage_V"] = (hi(59) | _u(d, 23, 2)) / 100
    return r


def decode_0a02(d: bytes) -> dict:
    if len(d) < 4:
        return {"error": "short"}
    n = d[3]
    if len(d) < 4 + 4 * n:
        return {"error": f"payload {len(d)} too short for {n} cells"}
    cells = [_u(d, 4 + 4 * i, 2) for i in range(n)]
    temps = [kelvin10_to_c(_u(d, 6 + 4 * i, 2)) for i in range(n)]
    return {"record_id": d[0], "pack_voltage_V": _u(d, 1, 2) / 100, "cell_count": n,
            "cells_mV": cells, "temps_C": temps,
            "min_mV": min(cells) if cells else None, "max_mV": max(cells) if cells else None,
            "delta_mV": (max(cells) - min(cells)) if cells else None,
            "extra_bytes": d[4 + 4 * n:].hex()}


def decode_0a03(d: bytes, cell_count: int = 16) -> dict:
    if len(d) < 13:
        return {"error": f"short payload {len(d)}"}
    mask = d[6] | d[7] << 8 | d[8] << 16 | d[9] << 24
    return {
        "record_id": d[0], "raw": d[:13].hex(),
        "protection": bits(d[1], PROTECT1) + bits(d[2], PROTECT2),
        "indicator": bits(d[3], INDICATOR), "control": bits(d[4], CONTROL),
        "fault": bits(d[5], FAULT),
        "balancing_mask": f"{mask:08X}",
        "balancing_cells": [i + 1 for i in range(min(cell_count, 32)) if mask >> i & 1],
        "alarm": bits(d[10], ALARM1) + bits(d[11], ALARM2),
        "cert_fault": [] if d[12] == 0xFF else bits(d[12], CERT),
    }


def decode_0a04(d: bytes) -> dict:
    if len(d) < 101:
        return {"error": f"short payload {len(d)}", "ascii_runs": ascii_runs(d)}
    return {"pack_address": d[0], "hardware_version": _ascii(d[1:11]), "software_version": _ascii(d[11:31]),
            "bms_serial": _ascii(d[31:51]), "pack_serial": _ascii(d[51:71]), "pack_protocol": _ascii(d[71:101])}


def decode_params(d: bytes) -> dict:
    if len(d) < 4:
        return {"error": "short"}
    start, count = _u(d, 0, 2), _u(d, 2, 2)
    vals = {f"{start + i:04X}": _u(d, 4 + 2 * i, 2) for i in range(count) if 4 + 2 * i + 2 <= len(d)}
    out: dict = {"start": f"{start:04X}", "count": count, "raw": vals}
    named = {}
    g = vals.get
    for reg, key, conv in [
        ("0008", "cells_in_series", lambda v: v),
        ("0009", "balance_start_mV", lambda v: v),
        ("000A", "balance_start_delta_mV", lambda v: v),
        ("001B", "cell_ov_protect_delay_ms", lambda v: v * 100),
        ("001C", "cell_ov_alarm_V", lambda v: v / 1000),
        ("001D", "cell_ov_protect_V", lambda v: v / 1000),
        ("001E", "cell_ov_recover_V", lambda v: v / 1000),
        ("0021", "cell_uv_alarm_V", lambda v: v / 1000),
        ("0022", "cell_uv_protect_V", lambda v: v / 1000),
        ("0023", "cell_uv_recover_V", lambda v: v / 1000),
        ("0005", "full_cutoff_raw", lambda v: v),
        ("0006", "full_cutoff_current_mA", lambda v: v),
    ]:
        if g(reg) is not None:
            named[key] = conv(g(reg))
    out["named"] = named
    return out


def decode_flags(cmd: int, d: bytes) -> dict:
    names = {0x080A: ["static_equalization"], 0x0808: ["heater_function", "heater_state_raw"],
             0x0809: ["standby_sleep_24h"], 0x0800: ["charge_fet_on"], 0x0801: ["discharge_fet_on"],
             0x0802: ["led_alarm", "buzzer"], 0x0803: ["current_limit", "gear_raw"]}[cmd]
    return {k: d[i] for i, k in enumerate(names) if i < len(d)} | {"raw": d.hex()}


def decode_000b(d: bytes) -> dict:
    if len(d) < 2:
        return {"error": "short", "raw": d.hex()}
    n = _u(d, 0, 2)
    codes = [f"{_u(d, 2 + 2 * i, 2):04X}" for i in range(n) if 2 + 2 * i + 2 <= len(d)]
    return {"codes": codes, "heater": "0001" in codes, "standby_sleep": "0002" in codes,
            "static_equalization_supported": "0003" in codes}


# byte 0 of 0A01/0A02/0A03 records: the vendor uses it as a map key ("pack address"),
# but on this BMS it is 2 in every reply while 0A00 and 0004 say pack 1, and the
# vendor UI falls back to "the only record" when it does not match
# (ShiShiFragment ~l.1511). Meaning GUESS (parallel/DIP address?); not used.


def _lp_strings(d: bytes, start: int = 0, count: int = 99) -> list[str]:
    """Consecutive length-prefixed ASCII strings: len(1) + bytes."""
    out, i = [], start
    while i < len(d) and len(out) < count:
        n = d[i]
        out.append(_ascii(d[i + 1:i + 1 + n]))
        i += 1 + n
    return out


def decode_0001(d: bytes) -> dict:  # CONFIRMED layout: 00, then 3 length-prefixed strings
    s = _lp_strings(d, 1, 3) if len(d) > 2 else []
    return dict(zip(("software_version", "internal_software_version", "hardware_version"), s)) | {"byte0": d[0] if d else None}


def decode_0002(d: bytes) -> dict:  # CONFIRMED: len(1) + ASCII; equals the label serial
    return {"serial": _lp_strings(d, 0, 1)[0] if d else ""}


def decode_0004(d: bytes) -> dict:  # CONFIRMED for 1 pack: addr(1) len(1) ASCII (+ 0x00)
    packs, i = [], 0
    while i + 2 <= len(d) and d[i + 1] and i + 2 + d[i + 1] <= len(d):
        packs.append({"pack_address": d[i], "bms_serial": _ascii(d[i + 2:i + 2 + d[i + 1]])})
        i += 2 + d[i + 1]
    return {"packs": packs, "trailing": d[i:].hex()}


def decode_0005(d: bytes) -> dict:  # CONFIRMED: len(1) + ASCII pack product code
    return {"pack_product_code": _lp_strings(d, 0, 1)[0] if d else ""}


def ascii_runs(d: bytes, min_len: int = 4) -> list[str]:
    runs, cur = [], bytearray()
    for b in d:
        if 0x20 <= b < 0x7F:
            cur.append(b)
        else:
            if len(cur) >= min_len:
                runs.append(cur.decode())
            cur = bytearray()
    if len(cur) >= min_len:
        runs.append(cur.decode())
    return runs


def decode(frame: Frame, cell_count: int = 16) -> dict:
    c, d = frame.base_cmd, frame.data
    base = {"cmd": f"{frame.cmd:04X}", "rtn": frame.rtn, "rtn_text": RTN_TEXT.get(frame.rtn, "?"),
            "src": frame.src, "dst": frame.dst, "len": len(d)}
    if frame.rtn:
        return base
    try:
        if c == 0x0A00:
            base["decoded"] = decode_0a00(d)
        elif c == 0x0A01:
            base["decoded"] = decode_0a01(d)
        elif c == 0x0A02:
            base["decoded"] = decode_0a02(d)
        elif c == 0x0A03:
            base["decoded"] = decode_0a03(d, cell_count)
        elif c == 0x0A04:
            base["decoded"] = decode_0a04(d)
        elif c == 0x0000:
            base["decoded"] = decode_params(d)
        elif c == 0x000B:
            base["decoded"] = decode_000b(d)
        elif c in (0x080A, 0x0808, 0x0809, 0x0800, 0x0801, 0x0802, 0x0803):
            base["decoded"] = decode_flags(c, d)
        elif c == 0x0001:
            base["decoded"] = decode_0001(d)
        elif c == 0x0002:
            base["decoded"] = decode_0002(d)
        elif c == 0x0004:
            base["decoded"] = decode_0004(d)
        elif c == 0x0005:
            base["decoded"] = decode_0005(d)
        elif c == 0x0007 and len(d) >= 6:
            base["decoded"] = {"bms_time": f"{2000 + d[0]:04d}-{d[1]:02d}-{d[2]:02d} {d[3]:02d}:{d[4]:02d}:{d[5]:02d}"}
        elif c == 0x000D and len(d) >= 4:
            base["decoded"] = {"can_protocol_id": _u(d, 0, 2), "rs485_protocol_id": _u(d, 2, 2)}
        else:
            base["decoded"] = {"ascii_runs": ascii_runs(d)}
    except (IndexError, ValueError) as e:  # never let a decode bug lose the capture
        base["decode_error"] = repr(e)
    return base


def decode_advert(manufacturer_data: dict[int, bytes]) -> list[dict]:
    """Interpret manufacturer data the way the vendor parser does (GUESS on AD type).

    The vendor reads the raw scan record: version(3) MAC(6) type 'PC'(2) provisioned(1)
    [serial ASCII]. bleak splits the first two bytes off as the company id, so they
    are re-joined here (little-endian) before parsing.
    """
    out = []
    for cid, payload in manufacturer_data.items():
        b = cid.to_bytes(2, "little") + bytes(payload)
        r = {"company_id": f"{cid:04X}", "raw": b.hex()}
        if len(b) >= 12:
            r.update({"version": f"{b[0]}.{b[1]}.{b[2]}", "mac_in_advert": ":".join(f"{x:02X}" for x in b[3:9]),
                      "type": b[9:11].hex().upper(), "type_is_PC": b[9:11] == b"PC", "provisioned": b[11] == 1,
                      "trailing_ascii": ascii_runs(b[12:], 4)})
        out.append(r)
    return out
