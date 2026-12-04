#!/usr/bin/env python3
"""Pre-commit guard: fail if any staged file contains a value from private/secrets.yaml.

Also checks hex and colon-less forms (for MAC addresses). Prints only file names and
secret *names*, never values.
Usage (repo root): python3 -I tools/check_no_secrets.py
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


# Values that are obviously placeholders (they occur in normal text such as `!secret`).
PLACEHOLDER_VALUES = {"secret", "password", "changeme"}
skipped = []


def secret_values():
    vals = {}
    for p in [ROOT / "private" / "secrets.yaml"]:
        if not p.exists():
            continue
        for line in p.read_text(encoding="utf-8").splitlines():
            m = re.match(r"^([A-Za-z0-9_]+):\s*(.+?)\s*$", line)
            if not m or line.lstrip().startswith("#"):
                continue
            v = m.group(2)
            if v[:1] in "\"'" and v[-1:] == v[:1]:
                v = v[1:-1]
            if len(v) < 6 or v.startswith("CHANGE_ME") or v.lower() in PLACEHOLDER_VALUES:
                skipped.append(m.group(1))
                continue
            forms = {v, v.encode().hex()}
            if re.fullmatch(r"([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}", v):
                forms |= {v.replace(":", ""), v.replace(":", "").lower(), v.lower()}
            vals[m.group(1)] = forms
    return vals


def main():
    staged = subprocess.run(["git", "diff", "--cached", "--name-only", "--diff-filter=ACMR"], cwd=ROOT,
                            capture_output=True, text=True, check=True).stdout.split()
    secrets = secret_values()
    bad = []
    for name in staged:
        blob = subprocess.run(["git", "show", f":{name}"], cwd=ROOT, capture_output=True, check=True).stdout
        text = blob.decode("utf-8", "replace").lower()
        for key, forms in secrets.items():
            if any(f.lower() in text for f in forms):
                bad.append((name, key))
    for name, key in bad:
        print(f"LEAK: staged file {name} contains the value of secret '{key}'")
    if skipped:
        print(f"not checked (placeholder or too short): {', '.join(skipped)}")
    print(f"checked {len(staged)} staged files against {len(secrets)} secrets: {'FAIL' if bad else 'clean'}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
