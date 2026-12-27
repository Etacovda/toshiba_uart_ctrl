# text_sensor.py  version 1.1.0  2026-12-28: what the heat pump is doing, and its fault code
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from . import ToshibaUART, CONF_TOSHIBAUART_ID

CONF_STATUS = "status"
CONF_FAULT = "fault"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TOSHIBAUART_ID): cv.use_id(ToshibaUART),
        cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(
            icon="mdi:heat-pump-outline"
        ),
        cv.Optional(CONF_FAULT): text_sensor.text_sensor_schema(
            icon="mdi:alert-circle-outline"
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TOSHIBAUART_ID])
    if status_config := config.get(CONF_STATUS):
        sens = await text_sensor.new_text_sensor(status_config)
        cg.add(hub.set_status_text_sensor(sens))
    if fault_config := config.get(CONF_FAULT):
        sens = await text_sensor.new_text_sensor(fault_config)
        cg.add(hub.set_fault_text_sensor(sens))
