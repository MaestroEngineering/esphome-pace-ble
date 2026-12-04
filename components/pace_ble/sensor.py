import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
)

from . import CONF_PACE_BLE_ID, PACE_BLE_CHILD_SCHEMA

MAX_CELLS = 32
UNIT_AMPERE_HOURS = "Ah"
UNIT_MILLISECOND = "ms"


def _v(**kw):
    return sensor.sensor_schema(unit_of_measurement=UNIT_VOLT, device_class=DEVICE_CLASS_VOLTAGE,
                                state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=3, **kw)


def _t(**kw):
    return sensor.sensor_schema(unit_of_measurement=UNIT_CELSIUS, device_class=DEVICE_CLASS_TEMPERATURE,
                                state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=1, **kw)


def _ah(**kw):
    return sensor.sensor_schema(unit_of_measurement=UNIT_AMPERE_HOURS, state_class=STATE_CLASS_MEASUREMENT,
                                accuracy_decimals=2, icon="mdi:battery-50", **kw)


def _n(icon, **kw):
    return sensor.sensor_schema(accuracy_decimals=0, icon=icon, **kw)


DIAG = {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}

SENSORS = {
    # 0A01
    "voltage": sensor.sensor_schema(unit_of_measurement=UNIT_VOLT, device_class=DEVICE_CLASS_VOLTAGE,
                                    state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=2),
    "current": sensor.sensor_schema(unit_of_measurement=UNIT_AMPERE, device_class=DEVICE_CLASS_CURRENT,
                                    state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=2),
    "power": sensor.sensor_schema(unit_of_measurement=UNIT_WATT, device_class=DEVICE_CLASS_POWER,
                                  state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=0),
    "state_of_charge": sensor.sensor_schema(unit_of_measurement=UNIT_PERCENT, device_class=DEVICE_CLASS_BATTERY,
                                            state_class=STATE_CLASS_MEASUREMENT, accuracy_decimals=0),
    "state_of_health": sensor.sensor_schema(unit_of_measurement=UNIT_PERCENT, state_class=STATE_CLASS_MEASUREMENT,
                                            accuracy_decimals=0, icon="mdi:heart-pulse"),
    "charge_cycles": _n("mdi:battery-sync", state_class=STATE_CLASS_TOTAL_INCREASING),
    "remaining_capacity": _ah(),
    "full_charge_capacity": _ah(),
    "design_capacity": _ah(**DIAG),
    "mosfet_temperature": _t(),
    "ambient_temperature": _t(),
    # 0A02
    "cell_count": _n("mdi:counter", **DIAG),
    "min_cell_voltage": _v(),
    "max_cell_voltage": _v(),
    "delta_cell_voltage": _v(),
    "average_cell_voltage": _v(),
    "min_voltage_cell": _n("mdi:battery-arrow-down"),
    "max_voltage_cell": _n("mdi:battery-arrow-up"),
    # 0A03
    "balancing_cell_count": _n("mdi:scale-balance", state_class=STATE_CLASS_MEASUREMENT),
    "balancing_bitmask": _n("mdi:scale-balance", **DIAG),
    "protection_bitmask": _n("mdi:shield-alert", **DIAG),
    "alarm_bitmask": _n("mdi:alert", **DIAG),
    "fault_bitmask": _n("mdi:alert-octagon", **DIAG),
    # 0000 (read-only view of the BMS configuration)
    "balance_start_voltage": _v(**DIAG),
    "balance_start_delta": _v(**DIAG),
    "cell_overvoltage_alarm_voltage": _v(**DIAG),
    "cell_overvoltage_protection_voltage": _v(**DIAG),
    "cell_overvoltage_recovery_voltage": _v(**DIAG),
    "cell_overvoltage_protection_delay": sensor.sensor_schema(unit_of_measurement="s",
                                                              device_class=DEVICE_CLASS_DURATION,
                                                              accuracy_decimals=1, **DIAG),
    "cell_undervoltage_alarm_voltage": _v(**DIAG),
    "cell_undervoltage_protection_voltage": _v(**DIAG),
    "cell_undervoltage_recovery_voltage": _v(**DIAG),
    # link diagnostics
    "crc_errors": _n("mdi:alert-circle-check", state_class=STATE_CLASS_TOTAL_INCREASING, **DIAG),
}

CELL_V = [f"cell_voltage_{i}" for i in range(1, MAX_CELLS + 1)]
CELL_T = [f"cell_temperature_{i}" for i in range(1, MAX_CELLS + 1)]

CONFIG_SCHEMA = PACE_BLE_CHILD_SCHEMA.extend(
    {cv.Optional(k): v for k, v in SENSORS.items()}
    | {cv.Optional(k): _v() for k in CELL_V}
    | {cv.Optional(k): _t() for k in CELL_T}
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_PACE_BLE_ID])
    for key in SENSORS:
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(getattr(hub, f"set_{key}_sensor")(s))
    for i, key in enumerate(CELL_V):
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(hub.set_cell_voltage_sensor(i, s))
    for i, key in enumerate(CELL_T):
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(hub.set_cell_temperature_sensor(i, s))
