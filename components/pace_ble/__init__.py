"""Read-only ESPHome component for PeiCheng / PACEEX BMSes over BLE.

Only sensor, binary_sensor and text_sensor platforms exist. There are no switches,
numbers, selects, buttons or actions, and the C++ side can only send six constant
read requests (see pace_protocol.h).
"""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import ble_client
from esphome.const import CONF_ID

CODEOWNERS = []
DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor"]
MULTI_CONF = True

CONF_PACE_BLE_ID = "pace_ble_id"
CONF_REQUEST_TIMEOUT = "request_timeout"
CONF_PARAMS_EVERY = "params_every"
CONF_EXPECTED_SERIAL = "expected_serial"

pace_ble_ns = cg.esphome_ns.namespace("pace_ble")
PaceBle = pace_ble_ns.class_("PaceBle", ble_client.BLEClientNode, cg.PollingComponent)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(PaceBle),
            cv.Optional(CONF_REQUEST_TIMEOUT, default="3s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=500), max=cv.TimePeriod(seconds=10)),
            ),
            cv.Optional(CONF_PARAMS_EVERY, default=10): cv.int_range(min=1, max=1000),
            # Compared with the serial the BMS reports (cmd 0002). Never published or logged.
            cv.Optional(CONF_EXPECTED_SERIAL): cv.string_strict,
        }
    )
    .extend(cv.polling_component_schema("15s"))
    .extend(ble_client.BLE_CLIENT_SCHEMA)
)

PACE_BLE_CHILD_SCHEMA = cv.Schema({cv.GenerateID(CONF_PACE_BLE_ID): cv.use_id(PaceBle)})


def validate_update_interval(config):
    if config["update_interval"].total_milliseconds < 5000:
        raise cv.Invalid("update_interval must be at least 5s (one poll is up to 6 BLE requests)")
    return config


FINAL_VALIDATE_SCHEMA = validate_update_interval


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)
    cg.add(var.set_request_timeout(config[CONF_REQUEST_TIMEOUT].total_milliseconds))
    cg.add(var.set_params_every(config[CONF_PARAMS_EVERY]))
    if CONF_EXPECTED_SERIAL in config:
        cg.add(var.set_expected_serial(config[CONF_EXPECTED_SERIAL]))
