#!/usr/bin/env python3
"""Copy private/*.yaml to build-check/ with THROWAWAY secrets, for compile/size checks only.

Firmware built from build-check/ cannot join your Wi-Fi or API; it is never for flashing.
Usage (repo root): python3 -I tools/make_build_check.py
"""
import base64
import os
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
src, dst = ROOT / "private", ROOT / "build-check"
dst.mkdir(mode=0o700, exist_ok=True)
for p in src.glob("*.yaml"):
    if p.name != "secrets.yaml":
        shutil.copyfile(p, dst / p.name)
(dst / "secrets.yaml").write_text(
    "# THROWAWAY values: compile/size checks only. Not for any real device.\n"
    'wifi_ssid: "build-check"\nwifi_password: "build-check-password"\n'
    f'api_encryption_key: "{base64.b64encode(os.urandom(32)).decode()}"\n'
    'wifi_ap_ssid: "build-check-ap"\nwifi_ap_password: "build-check-ap-pw"\n'
    'bms_mac: "00:00:00:00:00:01"\nbms_serial: "TESTSERIAL001"\n', encoding="utf-8")
os.chmod(dst / "secrets.yaml", 0o600)
print("build-check/ ready:", sorted(x.name for x in dst.iterdir()))
