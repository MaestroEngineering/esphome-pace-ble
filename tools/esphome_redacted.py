#!/usr/bin/env python3
"""Run `esphome <args>` and mask every value from the neighbouring secrets.yaml in its output.

Usage: python3 -I tools/esphome_redacted.py config private/my-device.yaml
The YAML's directory must contain secrets.yaml. Exit code is esphome's.
"""
import os
import re
import shutil
import subprocess
import sys


def load_secrets(path):
    vals = {}
    for line in open(path, encoding="utf-8"):
        m = re.match(r"^([A-Za-z0-9_]+):\s*(.+?)\s*$", line)
        if m and not line.lstrip().startswith("#"):
            v = m.group(2)
            if v[:1] in "\"'" and v[-1:] == v[:1]:
                v = v[1:-1]
            if len(v) >= 4:
                vals[m.group(1)] = v
    return vals


def main():
    yaml_path = next((a for a in sys.argv[1:] if a.endswith((".yaml", ".yml"))), None)
    secrets = {}
    if yaml_path:
        sp = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), "secrets.yaml")
        if os.path.exists(sp):
            secrets = load_secrets(sp)
    exe = shutil.which("esphome") or os.path.expanduser("~/.local/bin/esphome")
    proc = subprocess.Popen([exe, *sys.argv[1:]], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            errors="replace")
    ordered = sorted(secrets.items(), key=lambda kv: len(kv[1]), reverse=True)
    # Whole-token matches only, and never the `!secret` tag itself (a value can be a
    # common word, e.g. a placeholder, which must not mangle unrelated text).
    pats = [(name, re.compile(r"(?<![\w!])" + re.escape(val) + r"(?!\w)")) for name, val in ordered]
    for line in proc.stdout:
        for name, pat in pats:
            line = pat.sub(f"<secret:{name}>", line)
        sys.stdout.write(line)
        sys.stdout.flush()
    sys.exit(proc.wait())


if __name__ == "__main__":
    main()
