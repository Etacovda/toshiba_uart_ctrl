# sensor.py  version 1.1.0  2026-12-28: units and decimals for every value; counters are in hours
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from . import ToshibaUART, CONF_TOSHIBAUART_ID
from esphome.const import (
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_CURRENT,
    UNIT_CELSIUS,
    UNIT_AMPERE,
    DEVICE_CLASS_DURATION,
    UNIT_HOUR,
    UNIT_HERTZ,
    UNIT_REVOLUTIONS_PER_MINUTE,
    DEVICE_CLASS_FREQUENCY,
    DEVICE_CLASS_PRESSURE,
    STATE_CLASS_MEASUREMENT,
    ICON_TIMER,
    STATE_CLASS_TOTAL_INCREASING,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

ICON_HEAT_PUMP_O = "mdi:heat-pump-outline"
ICON_HEAT_PUMP = "mdi:heat-pump"
ICON_HVAC = "mdi:hvac"
ICON_BOILER = "mdi:water-boiler"
ICON_RADIATOR = "mdi:radiator"

ICON_THERMOMETER_WATER = "mdi:thermometer-water"
ICON_HOME_THERMOMETER = "mdi:home-thermometer"

CONF_ZONE1_WATER_TEMP = "zone1_water_temp"

CONF_HEADER_AMBIENT_TEMP    =   "header_ambient_temp"
CONF_CONDENSED_TEMP =   "condensed_temp"
CONF_INLET_TEMP =   "inlet_temp"
CONF_OUTLET_TEMP    =   "outlet_temp"
CONF_HEATER_OUTLET_TEMP =   "heater_outlet_temp"
CONF_HW_CYLINDER_TEMP   =   "hw_cylinder_temp"
CONF_MIXING_VALVE   =   "mixing_valve"
CONF_LOW_PRESSURE   =   "low_pressure"
CONF_HEAT_EXCHANGE_TEMP  =   "heat_exchange_temp"
CONF_OUTSIDE_AIR_TEMP    =   "outside_air_temp"
CONF_DISCHARGE_TEMP  =   "discharge_temp"
CONF_SUCTION_TEMP    =   "suction_temp"
CONF_HEAT_SINK_TEMP  =   "heat_sink_temp"
CONF_OUDOOR_UNIT_CURRENT    =   "oudoor_unit_current"
CONF_HEAT_EXCHANGER_OIL_TEMP =   "heat_exchanger_oil_temp"
CONF_COMPRESSOR_FREQ    =   "compressor_freq"
CONF_FAN_RPM    =   "fan_rpm"
CONF_OUTDOOR_PMV    =   "outdoor_pmv"
CONF_DISCHARGE_PRESSURE =   "discharge_pressure"
CONF_MICRO_COMPUTER_ENERGIZED_UPTIME    =   "micro_computer_energized_uptime"
CONF_HW_COMPRESSOR_UPTIME   =   "hw_compressor_uptime"
CONF_COOLING_COMPRESSOR_UPTIME  =   "cooling_compressor_uptime"
CONF_HEATING_COMPRESSOR_UPTIME  =   "heating_compressor_uptime"
CONF_AC_PUMP_UPTIME =   "ac_pump_uptime"
CONF_HW_CYLINDER_HEATER_OPERATION_UPTIME    =   "hw_cylinder_heater_operation_uptime"
CONF_BACKUP_HEATER_OPERATION_UPTIME =   "backup_heater_operation_uptime"
CONF_BOOSTER_HEATER_OPERATION_UPTIME    =   "booster_heater_operation_uptime"
CONF_DAMAGED_MESSAGES = "damaged_messages"

TYPES = [
    CONF_ZONE1_WATER_TEMP,
    CONF_HEADER_AMBIENT_TEMP,
    CONF_CONDENSED_TEMP,
    CONF_INLET_TEMP,
    CONF_OUTLET_TEMP,
    CONF_HEATER_OUTLET_TEMP,
    CONF_HW_CYLINDER_TEMP,
    CONF_MIXING_VALVE,
    CONF_LOW_PRESSURE,
    CONF_HEAT_EXCHANGE_TEMP,
    CONF_OUTSIDE_AIR_TEMP,
    CONF_DISCHARGE_TEMP,
    CONF_SUCTION_TEMP,
    CONF_HEAT_SINK_TEMP,
    CONF_OUDOOR_UNIT_CURRENT,
    CONF_HEAT_EXCHANGER_OIL_TEMP,
    CONF_COMPRESSOR_FREQ,
    CONF_FAN_RPM,
    CONF_OUTDOOR_PMV,
    CONF_DISCHARGE_PRESSURE,
    CONF_MICRO_COMPUTER_ENERGIZED_UPTIME,
    CONF_HW_COMPRESSOR_UPTIME,
    CONF_COOLING_COMPRESSOR_UPTIME,
    CONF_HEATING_COMPRESSOR_UPTIME,
    CONF_AC_PUMP_UPTIME,
    CONF_HW_CYLINDER_HEATER_OPERATION_UPTIME,
    CONF_BACKUP_HEATER_OPERATION_UPTIME,
    CONF_BOOSTER_HEATER_OPERATION_UPTIME,
    CONF_DAMAGED_MESSAGES,
]



def temperature(decimals=0):
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_CELSIUS,
        icon=ICON_THERMOMETER_WATER,
        accuracy_decimals=decimals,
        device_class=DEVICE_CLASS_TEMPERATURE,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def reading(unit=None, decimals=0, device_class=None, icon=None):
    options = {"accuracy_decimals": decimals, "state_class": STATE_CLASS_MEASUREMENT}
    if unit:
        options["unit_of_measurement"] = unit
    if device_class:
        options["device_class"] = device_class
    if icon:
        options["icon"] = icon
    return sensor.sensor_schema(**options)


def counter():
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_HOUR,
        icon=ICON_TIMER,
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        device_class=DEVICE_CLASS_DURATION,
    )


SCHEMAS = {
    CONF_ZONE1_WATER_TEMP: temperature(1),
    CONF_MIXING_VALVE: reading(icon="mdi:valve"),
    CONF_LOW_PRESSURE: reading("bar", 1, DEVICE_CLASS_PRESSURE),
    CONF_DISCHARGE_PRESSURE: reading("bar", 1, DEVICE_CLASS_PRESSURE),
    CONF_OUDOOR_UNIT_CURRENT: reading(UNIT_AMPERE, 1, DEVICE_CLASS_CURRENT),
    CONF_COMPRESSOR_FREQ: reading(UNIT_HERTZ, 0, DEVICE_CLASS_FREQUENCY),
    CONF_FAN_RPM: reading(UNIT_REVOLUTIONS_PER_MINUTE, icon="mdi:fan"),
    CONF_OUTDOOR_PMV: reading("pulses", icon="mdi:valve"),
    CONF_DAMAGED_MESSAGES: sensor.sensor_schema(
        icon="mdi:message-alert-outline",
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
}


def schema_for(key):
    if key in SCHEMAS:
        return SCHEMAS[key]
    return counter() if key.endswith("_uptime") else temperature()


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TOSHIBAUART_ID): cv.use_id(ToshibaUART),
        **{cv.Optional(key): schema_for(key) for key in TYPES},
    }
).extend(cv.COMPONENT_SCHEMA)


async def setup_conf(config, key, hub):
    if sensor_config := config.get(key):
        sens = await sensor.new_sensor(sensor_config)
        cg.add(getattr(hub, f"set_{key}_sensor")(sens))


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TOSHIBAUART_ID])
    for key in TYPES:
        await setup_conf(config, key, hub)