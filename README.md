# esphome-pace-ble

Unofficial, **read-only** ESPHome external component for BMSes that speak the
PeiCheng / PACEEX BLE protocol (BLE name `PC-xxxx`, service `FFF0`, frames
`9A … 9D` with CRC-16/MODBUS). Developed for a 16S LiFePO4 pack by static
analysis of the vendor app plus captures from the battery itself.

## Read-only by design

* The component can send exactly six constant read requests (`pace_protocol.h`,
  `REQUESTS[]`): `0A01` pack data, `0A02` cell voltages/temperatures, `0A03` status,
  `0000` configuration registers `0x0000–0x004D`, `0001` versions, `0002` serial.
  Every frame is re-checked by `is_allowed_request()` right before the single GATT
  write (`send_request_()`, characteristic `FFF2`).
* No switch, number, select or button platforms, no actions, no frame builder.
  `tests/test_static.py` enforces this.
* The ESPHome BLE client base writes the notification descriptor of `FFF1` to
  enable notifications. That is not a BMS command.
* `FF00` (the BLE module's Wi-Fi provisioning channel) and `FFF3` (module OTA)
  are never touched.

## Values never go stale

Entities are grouped by the request that feeds them. A timeout (after one
retry), a BMS error code, a bad CRC or an implausible payload invalidates that
group at once: sensors become `NaN` (Home Assistant shows *unknown*), binary
sensors are invalidated, and text sensors are emptied (ESPHome cannot mark text
sensors invalid). Disconnecting invalidates everything. As a backstop, data older
than three poll intervals is invalidated. `BMS Data Valid` and `BMS Connected`
always have a state.

## Use

```yaml
packages:
  bms: !include pace-ble-package.yaml   # from examples/
```

`examples/pace-ble-example.yaml` is a standalone config. Copy
`examples/secrets.yaml.example` to `secrets.yaml` (git-ignored) and replace every
value: all of them are fake. `bms_mac` is the battery's BLE address; `bms_serial`
is the serial printed on it, which is only compared with what the BMS reports and
shown as *BMS Serial Matches*, never published or logged.

Requires an ESP32 with Bluetooth (classic ESP32, C3, S3, C6; not S2) and works
best with `framework: esp-idf`. Most BMS BLE modules accept one connection at a
time: close the vendor phone app.

Tested with ESPHome 2026.9.1: config validates and compiles for a classic ESP32
(`esp-idf`); flash 69 %, RAM 57 % for the example (with fallback AP and captive
portal). Not yet run on hardware.

## Entities (16-cell example)

Pack: voltage, current, power, SOC, SOH, cycles, remaining/full/design capacity,
MOSFET and ambient temperature. Cells: 16 voltages, 4 temperatures, min/max/
average/delta and which cell is min/max. Status: balancing (any + per cell +
count + bitmask), charge/discharge MOSFET, protection/alarm/fault (any, cell
OV/UV, bitmasks, text lists), fully charged. Configuration (read-only):
balance start voltage and delta, cell OV/UV alarm/protection/recovery voltages,
OV delay. Diagnostics: connected, data valid, CRC errors, software/hardware
version, serial matches.

Sign of current (and so power) follows the BMS: positive while charging is
assumed but not yet confirmed on the wire.

## Tests

```sh
python3 -I -m unittest discover -s tests -t .
```

* `test_protocol_host.py` compiles the C++ protocol code with g++ and compares it
  with an independent reference decoder (`tests/reference/`) on synthetic frames
  with fake values, including 20-byte fragmented notifications and a corrupted
  frame. No data from a real battery is stored in this repository. To compare
  your own captures too, set `PACE_BLE_CAPTURES` to a folder of
  `<session>/notifications.jsonl` files.
* `test_static.py` checks the read-only guarantees and that examples use `!secret`.

## Licence

MIT, see [LICENSE](LICENSE). Copyright (c) 2026 Maestro Engineering.

All code here was written for this project; no code from the vendor app or from
other BMS projects is included. The component is built against ESPHome, whose
C++ runtime is GPLv3 (its Python code is MIT): a compiled firmware image that
contains ESPHome is therefore subject to the GPLv3 when you distribute it. The
MIT licence of this repository's own source is compatible with that.

Not affiliated with ESPHome, PACE, PeiCheng or Hi-Link.
