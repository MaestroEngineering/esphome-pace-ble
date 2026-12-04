"""Static guarantees for the read-only component and the published examples."""
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COMP = ROOT / "components" / "pace_ble"


def src(*names):
    return "\n".join((COMP / n).read_text() for n in names)


class ReadOnly(unittest.TestCase):
    def setUp(self):
        self.cpp = src("pace_ble.cpp", "pace_ble.h", "pace_protocol.h")
        self.py = src("__init__.py", "sensor.py", "binary_sensor.py", "text_sensor.py")

    def test_exactly_one_gatt_write_and_it_is_guarded(self):
        writes = re.findall(r"esp_ble_gattc_\w*write\w*", self.cpp)
        self.assertEqual(writes, ["esp_ble_gattc_write_char"])
        body = self.cpp[self.cpp.index("void PaceBle::send_request_(Req r) {"):]
        body = body[:body.index("\n}\n")]
        self.assertIn("pace_proto::REQUESTS[(size_t) r]", body)
        self.assertLess(body.index("is_allowed_request"), body.index("esp_ble_gattc_write_char"))
        self.assertIn("this->write_handle_", body)

    def test_no_other_bluetooth_or_parent_write_paths(self):
        for pat in (r"write_char_descr", r"prepare_write", r"execute_write", r"->write\(", r"\.write\(",
                    r"BLEWriterClientNode", r"ble_write"):
            self.assertIsNone(re.search(pat, self.cpp), pat)

    def test_no_frame_builder_or_write_bit_use(self):
        self.assertNotIn("WRITE_BIT |", self.cpp)
        self.assertNotIn("| WRITE_BIT", self.cpp)
        self.assertNotRegex(self.cpp, r"\b(build|make)_?frame", "no runtime frame construction")

    def test_only_reading_platforms(self):
        files = {p.name for p in COMP.iterdir() if p.suffix == ".py"}
        self.assertEqual(files, {"__init__.py", "sensor.py", "binary_sensor.py", "text_sensor.py"})
        imports = re.findall(r"from esphome\.components import ([\w, ]+)", self.py)
        imported = {x.strip() for line in imports for x in line.split(",")}
        self.assertEqual(imported, {"ble_client", "sensor", "binary_sensor", "text_sensor"})
        self.assertFalse(re.search(r"register_action|automation\.|ACTION_REGISTRY|import automation", self.py),
                         "no actions may be registered")


class Examples(unittest.TestCase):
    def test_examples_use_secrets(self):
        for p in (ROOT / "examples").glob("*.yaml"):
            if p.name.startswith("secrets"):
                continue
            t = p.read_text()
            for key in ("password", "ssid", "key", "mac_address", "expected_serial"):
                for m in re.finditer(rf"^\s*{key}:\s*(.+)$", t, re.M):
                    self.assertTrue(m.group(1).startswith("!secret"), f"{p.name}: {key} must use !secret")


if __name__ == "__main__":
    unittest.main()
