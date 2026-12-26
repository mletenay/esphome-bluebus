"""BlueBus / ECSBus photocell master for ESP32 and ESP8266 (ESPHome external component).

Protocol reverse-engineered by serge-45 (hackster.io, "Connecting BlueBus
Technology photocells to Arduino"). This is an independent re-implementation
using a hardware timer (gptimer on ESP32, timer1 on ESP8266).
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation, pins
from esphome.components import binary_sensor, sensor
from esphome.core import CORE
from esphome.const import (
    CONF_NUMBER,
    CONF_ADDRESS,
    CONF_DEVICES,
    CONF_ID,
    CONF_RX_PIN,
    CONF_STATUS,
    CONF_TX_PIN,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_PROBLEM,
    DEVICE_CLASS_SAFETY,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
)

CODEOWNERS = ["@mletenay"]
AUTO_LOAD = ["binary_sensor", "sensor"]

CONF_BIT_THIRD = "bit_third"
CONF_OBSTACLE = "obstacle"
CONF_ONLINE = "online"
CONF_CLEAR_CODE = "clear_code"
CONF_CLEAR_FRAMES = "clear_frames"
CONF_SIGNAL = "signal"
CONF_MAX_MISSED = "max_missed"
CONF_REDISCOVER_INTERVAL = "rediscover_interval"
CONF_REPLY_THRESHOLD = "reply_threshold"
CONF_TRACE = "trace"
CONF_BUS_FAULT = "bus_fault"
CONF_POWER_CYCLE_AFTER = "power_cycle_after"
CONF_LINK_QUALITY = "link_quality"
CONF_MIN_SIGNAL = "min_signal"

bluebus_ns = cg.esphome_ns.namespace("bluebus")
BlueBusComponent = bluebus_ns.class_("BlueBusComponent", cg.Component)
BlueBusDevice = bluebus_ns.class_("BlueBusDevice")
RescanAction = bluebus_ns.class_("RescanAction", automation.Action)
PowerCycleAction = bluebus_ns.class_("PowerCycleAction", automation.Action)
IsClearCondition = bluebus_ns.class_("IsClearCondition", automation.Condition)

DEVICE_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(BlueBusDevice),
        # Jumper address of the TX/RX pair (set both units identically).
        cv.Required(CONF_ADDRESS): cv.int_range(min=1, max=15),
        # Status code (low 3 bits of hi^lo key) meaning "RX synced to its TX";
        # any other code, or no valid reply, sets obstacle ON.
        cv.Optional(CONF_CLEAR_CODE, default=3): cv.int_range(min=0, max=7),
        # Beam clear needs this many consecutive frames in which the counter
        # (high nibble) advanced by 2..14. A stall (0, +1, -1) = obstacle at once.
        cv.Optional(CONF_CLEAR_FRAMES, default=6): cv.int_range(min=2, max=16),
        # Minimum average counter step x 10 for "clear" (PH1 ~50-60, PH100 ~35 when clear).
        cv.Optional(CONF_MIN_SIGNAL, default=25): cv.int_range(min=0, max=150),
        cv.Optional(CONF_SIGNAL): sensor.sensor_schema(
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:signal",
        ),
        # Share of valid replies to polls of this photocell, reported every 60 s.
        cv.Optional(CONF_LINK_QUALITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:check-network-outline",
        ),
        # Consecutive unanswered polls before the device is declared offline
        # (offline => obstacle = ON, fail-safe).
        cv.Optional(CONF_MAX_MISSED, default=3): cv.int_range(min=1, max=100),
        cv.Optional(CONF_OBSTACLE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_SAFETY,
        ),
        cv.Optional(CONF_ONLINE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_STATUS): sensor.sensor_schema(
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:numeric",
        ),
    }
)


def _no_gpio16_on_esp8266(config):
    if CORE.is_esp8266:
        for key in (CONF_TX_PIN, CONF_RX_PIN):
            if config[key][CONF_NUMBER] == 16:
                raise cv.Invalid(
                    "GPIO16 (D0) can't be used for BlueBus on ESP8266", path=[key]
                )
    return config


def _unique_addresses(devices):
    seen = set()
    for d in devices:
        if d[CONF_ADDRESS] in seen:
            raise cv.Invalid(f"Duplicate BlueBus address {d[CONF_ADDRESS]}")
        seen.add(d[CONF_ADDRESS])
    return devices


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(BlueBusComponent),
        # HIGH = bus powered (opto LED on -> MOSFET switches the bus on).
        cv.Required(CONF_TX_PIN): pins.internal_gpio_output_pin_schema,
        # LOW = device is drawing reply current (opto transistor conducting).
        cv.Required(CONF_RX_PIN): pins.internal_gpio_input_pin_schema,
        # One third of a bit. 560us -> 1.68ms bit, ~32ms frame (original timing).
        cv.Optional(CONF_BIT_THIRD, default="560us"): cv.All(
            cv.positive_time_period_microseconds,
            cv.Range(min=cv.TimePeriod(microseconds=400), max=cv.TimePeriod(microseconds=1000)),
        ),
        cv.Optional(CONF_REDISCOVER_INTERVAL, default="10s"): cv.positive_time_period_milliseconds,
        # After this many failed re-recognitions of an offline photocell, switch the bus
        # off for 1 s to reboot the photocells (once per offline episode; 0 = never).
        cv.Optional(CONF_POWER_CYCLE_AFTER, default=3): cv.int_range(min=0, max=100),
        # ON while the self-test sees a stuck RX line or an overloaded / shorted bus.
        cv.Optional(CONF_BUS_FAULT): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        # Reply pulse of >= N ticks (140 us each) = "1"; device sends ~4-5 for "0", ~8-9 for "1".
        cv.Optional(CONF_REPLY_THRESHOLD, default=7): cv.int_range(min=3, max=11),
        # Log every frame with the reply pulse lengths (DEBUG level), for checking the hardware.
        cv.Optional(CONF_TRACE, default=False): cv.boolean,
        cv.Optional(CONF_DEVICES, default=[]): cv.All(
            cv.ensure_list(DEVICE_SCHEMA), _unique_addresses
        ),
    }
).extend(cv.COMPONENT_SCHEMA)
CONFIG_SCHEMA = cv.All(
    CONFIG_SCHEMA,
    cv.only_on(["esp32", "esp8266"]),
    _no_gpio16_on_esp8266,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    # Keep the bit-timing ISR running while flash/cache is disabled (OTA, NVS
    # writes); otherwise the bus could be held at 0 V for several ms.
    # Both option names are set: the newer and the older IDF spelling.
    if CORE.is_esp8266:
        from esphome.components.esp8266.const import use_timer1

        use_timer1(f"bluebus {config[CONF_ID]}")
    if CORE.is_esp32:
        from esphome.components import esp32

        # gptimer driver is excluded from the build by default
        esp32.include_builtin_idf_component("esp_driver_gptimer")
        esp32.add_idf_sdkconfig_option("CONFIG_GPTIMER_ISR_CACHE_SAFE", True)
        esp32.add_idf_sdkconfig_option("CONFIG_GPTIMER_ISR_IRAM_SAFE", True)

    tx = await cg.gpio_pin_expression(config[CONF_TX_PIN])
    cg.add(var.set_tx_pin(tx))
    rx = await cg.gpio_pin_expression(config[CONF_RX_PIN])
    cg.add(var.set_rx_pin(rx))
    cg.add(var.set_bit_third_us(config[CONF_BIT_THIRD].total_microseconds))
    cg.add(var.set_reply_threshold(config[CONF_REPLY_THRESHOLD]))
    cg.add(var.set_trace(config[CONF_TRACE]))
    cg.add(var.set_rediscover_interval(config[CONF_REDISCOVER_INTERVAL].total_milliseconds))
    cg.add(var.set_power_cycle_after(config[CONF_POWER_CYCLE_AFTER]))
    if CONF_BUS_FAULT in config:
        s = await binary_sensor.new_binary_sensor(config[CONF_BUS_FAULT])
        cg.add(var.set_bus_fault_sensor(s))

    for dconf in config[CONF_DEVICES]:
        dev = cg.new_Pvariable(dconf[CONF_ID])
        cg.add(dev.set_address(dconf[CONF_ADDRESS]))
        cg.add(dev.set_clear_code(dconf[CONF_CLEAR_CODE]))
        cg.add(dev.set_clear_frames(dconf[CONF_CLEAR_FRAMES]))
        cg.add(dev.set_min_signal(dconf[CONF_MIN_SIGNAL]))
        if CONF_SIGNAL in dconf:
            s = await sensor.new_sensor(dconf[CONF_SIGNAL])
            cg.add(dev.set_signal_sensor(s))
        if CONF_LINK_QUALITY in dconf:
            s = await sensor.new_sensor(dconf[CONF_LINK_QUALITY])
            cg.add(dev.set_quality_sensor(s))
        cg.add(dev.set_max_missed(dconf[CONF_MAX_MISSED]))
        if CONF_OBSTACLE in dconf:
            s = await binary_sensor.new_binary_sensor(dconf[CONF_OBSTACLE])
            cg.add(dev.set_obstacle_sensor(s))
        if CONF_ONLINE in dconf:
            s = await binary_sensor.new_binary_sensor(dconf[CONF_ONLINE])
            cg.add(dev.set_online_sensor(s))
        if CONF_STATUS in dconf:
            s = await sensor.new_sensor(dconf[CONF_STATUS])
            cg.add(dev.set_status_sensor(s))
        cg.add(var.register_device(dev))


# ---------------------------------------------------------------------------
# Actions and conditions
# ---------------------------------------------------------------------------

BLUEBUS_ACTION_SCHEMA = automation.maybe_simple_id(
    {cv.GenerateID(): cv.use_id(BlueBusComponent)}
)


def _register_action(name, action_type):
    try:  # ESPHome >= 2026.x wants synchronous= on every action
        return automation.register_action(
            name, action_type, BLUEBUS_ACTION_SCHEMA, synchronous=True
        )
    except TypeError:
        return automation.register_action(name, action_type, BLUEBUS_ACTION_SCHEMA)


@_register_action("bluebus.rescan", RescanAction)
@_register_action("bluebus.power_cycle", PowerCycleAction)
async def bluebus_action_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    return var


@automation.register_condition(
    "bluebus.is_clear", IsClearCondition, BLUEBUS_ACTION_SCHEMA
)
async def bluebus_is_clear_to_code(config, condition_id, template_arg, args):
    var = cg.new_Pvariable(condition_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    return var
