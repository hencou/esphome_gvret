import re
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import canbus, time as time_
from esphome.components.canbus import CONF_BIT_RATE, CONF_CANBUS_ID, CanbusComponent
from esphome.const import CONF_ID, CONF_PORT, CONF_TIME_ID
from esphome.core import CORE, coroutine_with_priority

DEPENDENCIES = ["canbus", "network"]
AUTO_LOAD = ["socket"]

CONF_CAN = "can"
CONF_BUS_SPEED = "bus_speed"
CONF_READ_ONLY = "read_only"
CONF_UDP_DISCOVERY = "udp_discovery"

ns = cg.esphome_ns.namespace("canbus_gvret")
CanbusGVRET = ns.class_("CanbusGVRET", cg.Component)

CAN_BUS_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_CANBUS_ID): cv.use_id(CanbusComponent),
        cv.Optional(CONF_BUS_SPEED): cv.positive_int,
        cv.Optional(CONF_READ_ONLY): cv.boolean,
    }
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(CanbusGVRET),
        cv.Optional(CONF_TIME_ID): cv.use_id(time_.RealTimeClock),
        cv.Optional(CONF_PORT, default=23): cv.port,
        cv.Optional(CONF_READ_ONLY, default=False): cv.boolean,
        cv.Optional(CONF_UDP_DISCOVERY, default=True): cv.boolean,
        cv.Required(CONF_CAN): cv.ensure_list(CAN_BUS_SCHEMA),
    }
).extend(cv.COMPONENT_SCHEMA)


def _id_name(value) -> str:
    return str(getattr(value, "id", value))


def _find_canbus_config(canbus_id) -> dict | None:
    target_id = _id_name(canbus_id)
    for entry in CORE.config.get("canbus", []) or []:
        if isinstance(entry, dict) and CONF_ID in entry and _id_name(entry[CONF_ID]) == target_id:
            return entry
    return None


def _parse_bit_rate(bit_rate) -> int:
    if bit_rate is None:
        return 125000
    rate_str = str(bit_rate)
    if hasattr(canbus, "get_rate"):
        try:
            return int(canbus.get_rate(rate_str))
        except ValueError:
            pass
    match = re.match(r"(\d+)(?:K(\d+)?)?BPS", rate_str, re.IGNORECASE)
    if match:
        fraction = match.group(2) or "0"
        return int((float(match.group(1)) + float(f"0.{fraction}")) * 1000)
    return 125000


@coroutine_with_priority(45.0)
async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_udp_discovery(config[CONF_UDP_DISCOVERY]))

    if rtc := config.get(CONF_TIME_ID):
        rtc_component = await cg.get_variable(rtc)
        cg.add(var.set_real_time_clock(rtc_component))

    for canbus_config in config[CONF_CAN]:
        bus_id = canbus_config[CONF_CANBUS_ID]
        bus_var = await cg.get_variable(bus_id)
        target = _find_canbus_config(bus_id)

        if CONF_BUS_SPEED in canbus_config:
            bus_speed = canbus_config[CONF_BUS_SPEED]
        else:
            bus_speed = _parse_bit_rate(target.get(CONF_BIT_RATE) if target else None)

        bus_listen_only = bool(
            target and str(target.get("mode", "")).upper() in ("LISTENONLY", "LISTEN_ONLY")
        )
        bus_read_only = canbus_config.get(CONF_READ_ONLY, config[CONF_READ_ONLY]) or bus_listen_only

        cg.add(var.add_canbus(bus_var, bus_speed, bus_read_only))
