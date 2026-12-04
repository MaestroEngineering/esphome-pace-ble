import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_PACE_BLE_ID, PACE_BLE_CHILD_SCHEMA

# Text sensors cannot be marked invalid in ESPHome; on a failed read they are set to "".
TEXT = {
    "active_protections": text_sensor.text_sensor_schema(icon="mdi:shield-alert"),
    "active_alarms": text_sensor.text_sensor_schema(icon="mdi:alert"),
    "active_faults": text_sensor.text_sensor_schema(icon="mdi:alert-octagon"),
    "software_version": text_sensor.text_sensor_schema(icon="mdi:chip", entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
    "hardware_version": text_sensor.text_sensor_schema(icon="mdi:chip", entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
}

CONFIG_SCHEMA = PACE_BLE_CHILD_SCHEMA.extend({cv.Optional(k): v for k, v in TEXT.items()})


async def to_code(config):
    hub = await cg.get_variable(config[CONF_PACE_BLE_ID])
    for key in TEXT:
        if key in config:
            t = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(hub, f"set_{key}_text_sensor")(t))
