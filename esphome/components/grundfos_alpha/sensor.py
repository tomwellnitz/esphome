import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_CURRENT,
    CONF_ENERGY,
    CONF_FLOW,
    CONF_HEAD,
    CONF_POWER,
    CONF_SPEED,
    CONF_TIME_ID,
    CONF_VOLTAGE,
    DEVICE_CLASS_VOLUME_FLOW_RATE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_COUNTER,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CUBIC_METER_PER_HOUR,
    UNIT_REVOLUTIONS_PER_MINUTE,
    UNIT_SECOND,
)
import esphome.final_validate as fv
from esphome.types import ConfigType

from . import CONF_GRUNDFOS_ALPHA_ID, GrundfosAlpha

DEPENDENCIES = ["grundfos_alpha"]

CONF_ALARM_CODE = "alarm_code"
CONF_CLOCK_DEVIATION = "clock_deviation"
CONF_MEDIUM_TEMPERATURE = "medium_temperature"
CONF_OPERATING_HOURS = "operating_hours"
CONF_STARTS = "starts"
CONF_WARNING_CODE = "warning_code"

ICON_FAULT_CODE = "mdi:alert-circle-outline"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_GRUNDFOS_ALPHA_ID): cv.use_id(GrundfosAlpha),
        cv.Optional(CONF_FLOW): sensor.sensor_schema(
            unit_of_measurement=UNIT_CUBIC_METER_PER_HOUR,
            accuracy_decimals=3,
            device_class=DEVICE_CLASS_VOLUME_FLOW_RATE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_HEAD): sensor.sensor_schema(kind=sensor.LENGTH_M),
        cv.Optional(CONF_MEDIUM_TEMPERATURE): sensor.sensor_schema(
            kind=sensor.TEMPERATURE
        ),
        cv.Optional(CONF_VOLTAGE): sensor.sensor_schema(
            kind=sensor.VOLTAGE, accuracy_decimals=1
        ),
        cv.Optional(CONF_CURRENT): sensor.sensor_schema(
            kind=sensor.CURRENT, accuracy_decimals=3
        ),
        cv.Optional(CONF_POWER): sensor.sensor_schema(
            kind=sensor.POWER, accuracy_decimals=1
        ),
        cv.Optional(CONF_SPEED): sensor.sensor_schema(
            unit_of_measurement=UNIT_REVOLUTIONS_PER_MINUTE,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # The energy, operating hours and starts are held over the small fall after a power cut (see publish_)
        cv.Optional(CONF_ENERGY): sensor.sensor_schema(kind=sensor.ENERGY_KWH),
        cv.Optional(CONF_OPERATING_HOURS): sensor.sensor_schema(
            kind=sensor.DURATION_H,
            accuracy_decimals=1,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_STARTS): sensor.sensor_schema(
            icon=ICON_COUNTER,
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        # Grundfos fault codes, 0 = no fault
        cv.Optional(CONF_WARNING_CODE): sensor.sensor_schema(
            icon=ICON_FAULT_CODE,
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_ALARM_CODE): sensor.sensor_schema(
            icon=ICON_FAULT_CODE,
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_CLOCK_DEVIATION): sensor.sensor_schema(
            unit_of_measurement=UNIT_SECOND,
            accuracy_decimals=0,
            icon="mdi:clock-alert-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


def _final_validate(config: ConfigType) -> ConfigType:
    if CONF_CLOCK_DEVIATION not in config:
        return config
    full_config = fv.full_config.get()
    hub_path = full_config.get_path_for_id(config[CONF_GRUNDFOS_ALPHA_ID])[:-1]
    if CONF_TIME_ID not in full_config.get_config_for_path(hub_path):
        raise cv.Invalid(
            f"{CONF_CLOCK_DEVIATION} needs {CONF_TIME_ID} in the grundfos_alpha hub",
            path=[CONF_CLOCK_DEVIATION],
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_GRUNDFOS_ALPHA_ID])
    await sensor.sub_sensors(config, hub=hub).each(
        CONF_FLOW,
        CONF_HEAD,
        CONF_MEDIUM_TEMPERATURE,
        CONF_VOLTAGE,
        CONF_CURRENT,
        CONF_POWER,
        CONF_SPEED,
        CONF_ENERGY,
        CONF_OPERATING_HOURS,
        CONF_STARTS,
        CONF_WARNING_CODE,
        CONF_ALARM_CODE,
        CONF_CLOCK_DEVIATION,
    )
