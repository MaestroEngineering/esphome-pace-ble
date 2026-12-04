import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import (
    DEVICE_CLASS_BATTERY_CHARGING,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_PROBLEM,
    DEVICE_CLASS_RUNNING,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from . import CONF_PACE_BLE_ID, PACE_BLE_CHILD_SCHEMA

MAX_CELLS = 32
DIAG = {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}
PROBLEM = {"device_class": DEVICE_CLASS_PROBLEM}

BINARY = {
    "balancing": binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_RUNNING, icon="mdi:scale-balance"),
    "charge_mosfet": binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_BATTERY_CHARGING),
    "discharge_mosfet": binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_RUNNING),
    "protection_active": binary_sensor.binary_sensor_schema(**PROBLEM),
    "alarm_active": binary_sensor.binary_sensor_schema(**PROBLEM),
    "fault_active": binary_sensor.binary_sensor_schema(**PROBLEM),
    "cell_overvoltage_protection": binary_sensor.binary_sensor_schema(**PROBLEM),
    "cell_undervoltage_protection": binary_sensor.binary_sensor_schema(**PROBLEM),
    "cell_overvoltage_alarm": binary_sensor.binary_sensor_schema(**PROBLEM),
    "cell_undervoltage_alarm": binary_sensor.binary_sensor_schema(**PROBLEM),
    "fully_charged": binary_sensor.binary_sensor_schema(icon="mdi:battery"),
    "serial_matches": binary_sensor.binary_sensor_schema(icon="mdi:identifier", **DIAG),
    "connected": binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_CONNECTIVITY, **DIAG),
    "data_valid": binary_sensor.binary_sensor_schema(icon="mdi:check-network", **DIAG),
}
CELL_B = [f"balancing_cell_{i}" for i in range(1, MAX_CELLS + 1)]

CONFIG_SCHEMA = PACE_BLE_CHILD_SCHEMA.extend(
    {cv.Optional(k): v for k, v in BINARY.items()}
    | {cv.Optional(k): binary_sensor.binary_sensor_schema(icon="mdi:scale-balance") for k in CELL_B}
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_PACE_BLE_ID])
    for key in BINARY:
        if key in config:
            b = await binary_sensor.new_binary_sensor(config[key])
            cg.add(getattr(hub, f"set_{key}_binary_sensor")(b))
    for i, key in enumerate(CELL_B):
        if key in config:
            b = await binary_sensor.new_binary_sensor(config[key])
            cg.add(hub.set_balancing_cell_binary_sensor(i, b))
