"""
=== config.py ===

Central configuration for the 4WD Emergency Response Rover.

ALL pin assignments, MDD10A V2 parameters, sensor calibration values and
safety thresholds live here so the rest of the codebase never hard-codes a
magic number. Adjust hardware wiring in ONE place.

-----------------------------------------------------------------------------
WIRING DIAGRAM (textual)
-----------------------------------------------------------------------------

                        +-----------------------+
   24V BATTERY  +------>| MDD10A #1 (LEFT side)  |
                |       |  Vmotor 6-30V          |
                |       |  Ch A -> Front-Left RS550 motor
                |       |  Ch B -> Rear-Left  RS550 motor
                |       +-----------------------+
                |          DIR1=GPIO22  PWM1=GPIO23  (Front-Left)
                |          DIR2=GPIO24  PWM2=GPIO25  (Rear-Left)
                |          ENA1/ENA2 -> tied to 5V (always enabled)
                |
                |       +-----------------------+
                +------>| MDD10A #2 (RIGHT side) |
                        |  Ch A -> Front-Right RS550 motor
                        |  Ch B -> Rear-Right  RS550 motor
                        +-----------------------+
                           DIR3=GPIO5   PWM3=GPIO6   (Front-Right)
                           DIR4=GPIO13  PWM4=GPIO19  (Rear-Right)
                           ENA3/ENA4 -> tied to 5V (always enabled)

   MCP3008 ADC (SPI0): MOSI=GPIO10 MISO=GPIO9 SCLK=GPIO11 CE0=GPIO8
       CH0 -> MQ135 (air quality)
       CH1 -> MQ5   (flammable gas)
       CH2 -> LM35  (temperature)
       CH7 -> (optional) battery voltage divider

   HC-SR04 ultrasonic sensors (5V, ECHO through level shifter / divider!)
   SG90 servo -> GPIO18 (first-aid latch)

-----------------------------------------------------------------------------
!!! IMPORTANT HARDWARE WARNING - GPIO PIN CONFLICTS IN THE SUPPLIED SPEC !!!
-----------------------------------------------------------------------------
The component list as delivered re-uses several GPIO lines on more than one
device. A single GPIO can only drive ONE device. The conflicts are:

    GPIO22 : Front-Left motor DIR1   AND  Front-Right ultrasonic TRIG
    GPIO23 : Front-Left motor PWM1   AND  Front-Right ultrasonic ECHO
    GPIO5  : Front-Right motor DIR3  AND  Rear-Center ultrasonic TRIG
    GPIO6  : Front-Right motor PWM3  AND  Rear-Center ultrasonic ECHO
    GPIO17 : Front-Left ultrasonic TRIG AND Front-Center ultrasonic ECHO

These MUST be resolved physically before powering motors + sensors together.
`validate_pin_assignments()` (below) detects them at start-up and logs a
CRITICAL warning. The values are kept EXACTLY as specified so you can see the
conflict; a "_SAFE" alternative map is provided and can be enabled by setting
USE_SAFE_PINMAP = True once you have re-wired.
"""

# ---------------------------------------------------------------------------
# GLOBAL RUN-TIME FLAGS
# ---------------------------------------------------------------------------
# TEST_MODE = True  -> no real GPIO touched, hardware is fully simulated so you
#                      can develop the web UI on a laptop. Auto-detected below
#                      if the GPIO backend import fails.
TEST_MODE = False

# Set True after you have re-wired to remove the documented pin conflicts.
USE_SAFE_PINMAP = False

# GPIO backend preference order. The driver layer tries each in turn.
#   "lgpio"   - recommended on Raspberry Pi 5 (RP1 chip)
#   "pigpio"  - hardware-timed PWM / servo (needs `sudo pigpiod`)
#   "RPi.GPIO"- legacy (works on Pi <=4, limited on Pi 5)
GPIO_BACKEND_PREFERENCE = ("pigpio", "lgpio", "RPi.GPIO")

# ---------------------------------------------------------------------------
# MDD10A V2 MOTOR DRIVER PARAMETERS
# ---------------------------------------------------------------------------
PWM_FREQUENCY_HZ = 20_000        # MDD10A V2 requires 20 kHz PWM (silent, smooth)
DIR_SETTLE_TIME_S = 0.010        # 10 ms: set DIR pin BEFORE ramping PWM
MOTOR_MIN_DUTY = 0               # %
MOTOR_MAX_DUTY = 100             # %

# Direction logic: HIGH = forward, LOW = reverse (per spec)
DIR_FORWARD = 1
DIR_REVERSE = 0

# Motor pin map.  Key = logical motor name.
# Each entry: dict(dir=<gpio>, pwm=<gpio>, side="left"/"right")
MOTOR_PINS = {
    "front_left":  {"dir": 22, "pwm": 23, "side": "left"},
    "rear_left":   {"dir": 24, "pwm": 25, "side": "left"},
    "front_right": {"dir": 5,  "pwm": 6,  "side": "right"},
    "rear_right":  {"dir": 13, "pwm": 19, "side": "right"},
}

# Conflict-free alternative (enable with USE_SAFE_PINMAP = True after rewiring).
# Motors keep their pins; sensors below move to free pins.
MOTOR_PINS_SAFE = MOTOR_PINS  # motors are internally consistent, no change needed

# ---------------------------------------------------------------------------
# HC-SR04 ULTRASONIC SENSORS
# ---------------------------------------------------------------------------
# As supplied (CONTAINS CONFLICTS - see warning above)
ULTRASONIC_PINS = {
    "front_left":   {"trig": 17, "echo": 27},
    "front_center": {"trig": 4,  "echo": 17},   # echo conflicts with FL trig
    "front_right":  {"trig": 22, "echo": 23},   # conflicts with motor FL
    "rear_center":  {"trig": 5,  "echo": 6},    # conflicts with motor FR
}

# Conflict-free alternative using spare BCM pins (verify against your HAT!)
ULTRASONIC_PINS_SAFE = {
    "front_left":   {"trig": 16, "echo": 26},
    "front_center": {"trig": 20, "echo": 21},
    "front_right":  {"trig": 12, "echo": 7},
    "rear_center":  {"trig": 14, "echo": 15},
}

SOUND_SPEED_CM_PER_S = 34300.0   # speed of sound, cm/s (used as distance = t*343/2)
ULTRASONIC_TIMEOUT_S = 0.04      # ~6.8 m max range before we declare "no echo"
ULTRASONIC_MAX_CM = 400.0        # clamp / "no obstacle" value
ULTRASONIC_SETTLE_S = 0.06       # min spacing between sensor pings to avoid cross-talk

# ---------------------------------------------------------------------------
# MCP3008 ADC (SPI)
# ---------------------------------------------------------------------------
SPI_BUS = 0
SPI_DEVICE = 0                   # CE0 -> GPIO8
SPI_MAX_SPEED_HZ = 1_350_000
ADC_VREF = 3.3                   # MCP3008 reference voltage
ADC_MAX_COUNTS = 1023            # 10-bit ADC (0..1023)

ADC_CHANNELS = {
    "mq135": 0,                  # air quality
    "mq5":   1,                  # flammable gas
    "lm35":  2,                  # temperature
    "battery": 7,                # optional voltage divider
}

# Battery voltage divider: Vbat = Vadc * (R1+R2)/R2
BATTERY_DIVIDER_RATIO = (100_000 + 10_000) / 10_000   # e.g. 100k/10k -> /11
BATTERY_FULL_V = 25.2            # 6S Li-ion nominal full
BATTERY_EMPTY_V = 19.8           # cut-off

SENSOR_FILTER_WINDOW = 5         # moving-average window for ADC
SENSOR_READ_PERIOD_S = 0.5       # ADC + broadcast cadence

# ---------------------------------------------------------------------------
# SG90 SERVO (first-aid latch)
# ---------------------------------------------------------------------------
SERVO_PIN = 18
SERVO_CLOSED_DEG = 0
SERVO_RELEASED_DEG = 90
SERVO_RELEASE_HOLD_S = 1.0
# SG90 pulse widths (microseconds) for 0..180 degrees
SERVO_MIN_PULSE_US = 500
SERVO_MAX_PULSE_US = 2500
SERVO_RANGE_DEG = 180

# ---------------------------------------------------------------------------
# CONTROL LOOP RATES
# ---------------------------------------------------------------------------
MOTOR_COMMAND_RATE_HZ = 20       # joystick -> motor update rate
MOTOR_STATUS_RATE_HZ = 10        # motor speed broadcast
JOYSTICK_DEADZONE_PCT = 12.0     # % deadzone on each axis
WATCHDOG_TIMEOUT_S = 2.0         # no command for this long -> stop

# ---------------------------------------------------------------------------
# AUTONOMOUS OBSTACLE-AVOIDANCE THRESHOLDS (cm)
# ---------------------------------------------------------------------------
AUTO_FRONT_STOP_CM = 30          # front-center stop threshold
AUTO_SIDE_TURN_CM = 25           # side turn threshold
AUTO_REAR_STOP_CM = 30           # rear stop while reversing
AUTO_FORWARD_SPEED = 30          # cruise speed %
AUTO_TURN_SPEED = 45             # turn-in-place speed %
AUTO_REVERSE_SPEED = 25          # reverse speed %
AUTO_LOOP_RATE_HZ = 10

# ---------------------------------------------------------------------------
# SAFETY THRESHOLDS
# ---------------------------------------------------------------------------
TEMP_WARN_C = 50.0               # dashboard alarm
TEMP_THERMAL_DERATE_C = 55.0     # reduce max PWM by 50%
TEMP_CUTOFF_C = 60.0             # disable motors entirely

MQ135_ALARM_PCT = 70.0           # dashboard alarm
MQ5_ALARM_PCT = 60.0             # dashboard alarm
GAS_SPEED_LIMIT_MQ5_PCT = 70.0   # MQ5 above this -> limit speed
GAS_SPEED_LIMIT_MQ135_PCT = 80.0 # MQ135 above this -> limit speed
GAS_REDUCED_MAX_SPEED = 20.0     # max speed % under gas alarm

THERMAL_DERATE_FACTOR = 0.5      # multiply max PWM by this when hot

# Software current limiting (MDD10A current-sense optional)
CURRENT_LIMIT_A = 8.0            # per channel
CURRENT_SENSE_ENABLED = False    # set True if you wired CS pins to ADC
MOTOR_STALL_CURRENT_A = 30.0     # RS550 approx stall (for software estimate)

# Ultrasonic UI colour thresholds (cm)
DIST_GREEN_CM = 50               # >= green
DIST_YELLOW_CM = 30              # 30..50 yellow, <30 red

# ---------------------------------------------------------------------------
# SENSOR CALIBRATION (gas sensors auto-calibrate baseline on boot)
# ---------------------------------------------------------------------------
GAS_CALIBRATION_SAMPLES = 20
# Fallback baselines (raw ADC counts) used if calibration is skipped
MQ135_BASELINE_DEFAULT = 120
MQ5_BASELINE_DEFAULT = 100
# Max raw counts mapped to 100%
GAS_FULLSCALE_COUNTS = ADC_MAX_COUNTS

# LM35: 10 mV/degC. temperature_C = adc_voltage * 100
LM35_MV_PER_C = 10.0

# ---------------------------------------------------------------------------
# LOGGING
# ---------------------------------------------------------------------------
LOG_FILE = "/var/log/rover.log"
LOG_FALLBACK_FILE = "rover.log"  # used if /var/log not writable (dev)
LOG_MAX_BYTES = 2_000_000
LOG_BACKUP_COUNT = 5
FIRSTAID_LOG_FILE = "firstaid_releases.log"

# ---------------------------------------------------------------------------
# WEB SERVER
# ---------------------------------------------------------------------------
WEB_HOST = "0.0.0.0"
WEB_PORT = 5000

# Runtime-adjustable thresholds exposed at /config. Maps friendly key -> module
# attribute name in this file.
RUNTIME_CONFIG_KEYS = [
    "TEMP_WARN_C", "TEMP_THERMAL_DERATE_C", "TEMP_CUTOFF_C",
    "MQ135_ALARM_PCT", "MQ5_ALARM_PCT",
    "AUTO_FRONT_STOP_CM", "AUTO_SIDE_TURN_CM", "AUTO_REAR_STOP_CM",
    "AUTO_FORWARD_SPEED", "AUTO_TURN_SPEED", "AUTO_REVERSE_SPEED",
    "JOYSTICK_DEADZONE_PCT", "WATCHDOG_TIMEOUT_S",
    "CURRENT_LIMIT_A", "GAS_REDUCED_MAX_SPEED",
]


# ---------------------------------------------------------------------------
# HELPERS
# ---------------------------------------------------------------------------
def get_motor_pins():
    """Return the active motor pin map (safe or raw)."""
    return MOTOR_PINS_SAFE if USE_SAFE_PINMAP else MOTOR_PINS


def get_ultrasonic_pins():
    """Return the active ultrasonic pin map (safe or raw)."""
    return ULTRASONIC_PINS_SAFE if USE_SAFE_PINMAP else ULTRASONIC_PINS


def validate_pin_assignments():
    """
    Scan every configured GPIO and return a list of conflict description
    strings (empty list == OK). Called once at start-up; the result is logged
    as CRITICAL so the operator cannot miss a double-driven pin.
    """
    usage = {}   # gpio -> list of "device.role"

    def claim(gpio, who):
        usage.setdefault(gpio, []).append(who)

    for name, p in get_motor_pins().items():
        claim(p["dir"], f"motor:{name}.DIR")
        claim(p["pwm"], f"motor:{name}.PWM")

    for name, p in get_ultrasonic_pins().items():
        claim(p["trig"], f"ultra:{name}.TRIG")
        claim(p["echo"], f"ultra:{name}.ECHO")

    claim(SERVO_PIN, "servo:firstaid")
    # SPI pins are handled by the SPI peripheral, list them so we don't reuse
    for gpio, who in ((10, "spi.MOSI"), (9, "spi.MISO"),
                      (11, "spi.SCLK"), (8, "spi.CE0")):
        claim(gpio, who)

    conflicts = []
    for gpio, owners in usage.items():
        if len(owners) > 1:
            conflicts.append(f"GPIO{gpio} driven by {', '.join(owners)}")
    return conflicts


def update_runtime_value(key, value):
    """
    Update a whitelisted threshold at runtime (used by /config web page).
    Returns (ok, message). Casts to the existing attribute's type.
    """
    if key not in RUNTIME_CONFIG_KEYS:
        return False, f"'{key}' is not runtime-adjustable"
    current = globals().get(key)
    try:
        caster = type(current) if current is not None else float
        globals()[key] = caster(value)
        return True, f"{key} = {globals()[key]}"
    except (ValueError, TypeError) as exc:
        return False, f"bad value for {key}: {exc}"


def snapshot_runtime_config():
    """Return the current value of every runtime-adjustable key."""
    return {k: globals().get(k) for k in RUNTIME_CONFIG_KEYS}
