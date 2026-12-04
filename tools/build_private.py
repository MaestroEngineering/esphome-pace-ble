#!/usr/bin/env python3
"""Build the REAL images for a private target: rollback (your unchanged config) and BMS.

Compile only: this script never uploads, flashes or runs OTA.
Refuses to run while private/secrets.yaml still holds placeholders, because an image
built with placeholder Wi-Fi/API secrets would lock you out of the device.
The rollback YAML must not set build_path; the BMS YAML must set
`esphome: build_path: build/<name>-bms` so the two builds never overwrite each other.
Output: private/firmware/<UTC stamp>-esphome-<version>/{rollback,bms}/ + SHA256SUMS.
Usage (repo root):
  python3 -I tools/build_private.py private/<device>.yaml private/<device>-bms.yaml
"""
import datetime as dt
import hashlib
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PRIV = ROOT / "private"
PLACEHOLDERS = re.compile(r"CHANGE_ME|^\s*(api_encryption_key|wifi_ap_password):\s*['\"]?secret['\"]?\s*$", re.M)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    targets = {"rollback": Path(sys.argv[1]).resolve(), "bms": Path(sys.argv[2]).resolve()}
    for p in targets.values():
        if p.parent != PRIV or not p.exists():
            sys.exit(f"{p} must be an existing YAML in {PRIV}")
    sec = (PRIV / "secrets.yaml").read_text(encoding="utf-8")
    if PLACEHOLDERS.search(sec):
        sys.exit("private/secrets.yaml still contains placeholders (CHANGE_ME / 'secret'). "
                 "Fill in the real Wi-Fi, API key and fallback-AP values first.")
    version = subprocess.run([shutil.which("esphome") or "esphome", "version"], capture_output=True, text=True,
                             check=True).stdout.split()[-1]
    out = PRIV / "firmware" / f"{dt.datetime.now(dt.timezone.utc):%Y%m%dT%H%M%SZ}-esphome-{version}"
    sums = []
    for label, yaml in targets.items():
        print(f"== compiling {label}: {yaml.name}")
        before = {b: b.stat().st_mtime for b in (PRIV / ".esphome").rglob("firmware.*.bin")}
        r = subprocess.run([sys.executable, "-I", str(ROOT / "tools" / "esphome_redacted.py"), "compile",
                            str(yaml)], cwd=ROOT)
        if r.returncode:
            sys.exit(f"compile of {yaml.name} failed")
        # the binaries this compile just wrote (new or newer than before)
        bins = [b for b in (PRIV / ".esphome").rglob("firmware.*.bin")
                if b.name in ("firmware.factory.bin", "firmware.ota.bin") and before.get(b) != b.stat().st_mtime]
        build = PRIV / ".esphome"
        if not bins:
            sys.exit(f"no firmware binaries found under {build}")
        dst = out / label
        dst.mkdir(parents=True)
        for b in bins:
            shutil.copy2(b, dst / b.name)
            sums.append(f"{hashlib.sha256(b.read_bytes()).hexdigest()}  {label}/{b.name}")
    (out / "SHA256SUMS").write_text("\n".join(sums) + "\n")
    print("\n".join(sums))
    print(f"Images in {out}. Nothing was uploaded.")


if __name__ == "__main__":
    main()
