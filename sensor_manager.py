"""
=== sensor_manager.py ===

All non-motor sensing + the first-aid servo for the rover:

  * MCP3008 ADC over SPI  -> MQ135 (air), MQ5 (gas), LM35 (temp), battery
  * 4x HC-SR04 ultrasonic -> front L/C/R + rear distances
  * SG90 servo            -> first-aid compartment latch

Design points
-------------
* Runs its own background thread that refreshes the ADC every
  SENSOR_READ_PERIOD_S and exposes the latest smoothed values through
  `get_latest()` (the web layer just reads that dict).
* Gas sensors (MQ135 / MQ5) auto-calibrate a clean-air baseline on start and
  map raw counts to a 0-100% scale relative to it.
* Moving-average filter (window SENSOR_FILTER_WINDOW) smooths ADC noise.
* HC-SR04 ECHO lines are 5V -- you MUST level-shift / divide them down to 3.3V
  before the Pi GPIO. The code assumes that is done in hardware.
* Everything degrades gracefully: an SPI failure or a missing echo returns a
  safe sentinel instead of crashing the loop.
"""

import time
import threading
import logging
from collections import deque

import config
from gpio_backend import GPIO

log = logging.getLogger("rover.sensors")

# spidev is optional (absent on a dev laptop / in TEST_MODE).
try:
    import spidev  # noqa: F401
    _HAVE_SPIDEV = True
except Exception:  # noqa: BLE001
    _HAVE_SPIDEV = False


class _MCP3008:
    """Minimal MCP3008 reader. Simulates plausible values when no SPI present."""

    def __init__(self, simulate):
        self.simulate = simulate or not _HAVE_SPIDEV
        self.spi = None
        if self.simulate:
            log.warning("MCP3008 in SIMULATION mode")
            self._sim_tick = 0
            return
        try:
            import spidev
            self.spi = spidev.SpiDev()
            self.spi.open(config.SPI_BUS, config.SPI_DEVICE)
            self.spi.max_speed_hz = config.SPI_MAX_SPEED_HZ
            self.spi.mode = 0
            log.info("MCP3008 SPI opened (bus %d dev %d)",
                     config.SPI_BUS, config.SPI_DEVICE)
        except Exception as exc:  # noqa: BLE001
            log.error("MCP3008 SPI open failed (%s) -> simulation", exc)
            self.simulate = True

    def read(self, channel):
        """Return a 10-bit (0..1023) reading for `channel` (0..7)."""
        if not 0 <= channel <= 7:
            raise ValueError("MCP3008 channel must be 0..7")
        if self.simulate:
            return self._sim_read(channel)
        try:
            # Start bit, single-ended, channel select. Standard 3-byte xfer.
            cmd = [1, (8 + channel) << 4, 0]
            r = self.spi.xfer2(cmd)
            return ((r[1] & 3) << 8) | r[2]
        except Exception as exc:  # noqa: BLE001
            log.error("MCP3008 read ch%d failed: %s", channel, exc)
            return 0

    def _sim_read(self, channel):
        # Deterministic-ish wander so the dashboard looks alive on a laptop.
        self._sim_tick += 1
        base = {0: 150, 1: 130, 2: 220, 7: 930}.get(channel, 100)
        wobble = (self._sim_tick * (channel + 3)) % 40
        return min(config.ADC_MAX_COUNTS, base + wobble)

    def close(self):
        if self.spi is not None:
            try:
                self.spi.close()
            except Exception:  # noqa: BLE001
                pass


class SensorManager:
    """Owns the ADC thread, ultrasonic ranging and the first-aid servo."""

    def __init__(self, gpio=None):
        self.gpio = gpio or GPIO()
        self.adc = _MCP3008(simulate=self.gpio.simulated)

        self.ultra_pins = config.get_ultrasonic_pins()

        # Moving-average buffers for the analog channels.
        self._buffers = {k: deque(maxlen=config.SENSOR_FILTER_WINDOW)
                         for k in ("mq135", "mq5", "lm35", "battery")}

        self._lock = threading.Lock()
        self._latest = self._blank_reading()

        self._mq135_baseline = config.MQ135_BASELINE_DEFAULT
        self._mq5_baseline = config.MQ5_BASELINE_DEFAULT

        self._servo_lock = threading.Lock()
        self._running = False
        self._thread = None

        self._init_gpio()

    # ---------------------------------------------------------------- setup
    def _init_gpio(self):
        # Ultrasonic TRIG = output (low), ECHO = input.
        for name, p in self.ultra_pins.items():
            self.gpio.setup_output(p["trig"], initial=0)
            self.gpio.setup_input(p["echo"], pull="down")
        # Servo: park closed.
        self.gpio.setup_output(config.SERVO_PIN, initial=0)
        self._servo_to_angle(config.SERVO_CLOSED_DEG)
        log.info("Sensor GPIO initialised (sim=%s)", self.gpio.simulated)

    @staticmethod
    def _blank_reading():
        return {
            "mq135_pct": 0.0, "mq5_pct": 0.0, "temperature_c": 0.0,
            "battery_v": 0.0, "battery_pct": 0.0,
            "distances": {k: config.ULTRASONIC_MAX_CM
                          for k in ("front_left", "front_center",
                                    "front_right", "rear_center")},
            "timestamp": 0.0,
        }

    # -------------------------------------------------------- calibration
    def calibrate_gas_baseline(self):
        """
        Sample the gas sensors in (assumed) clean air and store the baseline.
        Called once at start-up. MQ sensors also need a physical warm-up; this
        only fixes the zero point of the 0-100% mapping.
        """
        log.info("Calibrating gas sensor baselines (clean-air)...")
        mq135_samples, mq5_samples = [], []
        for _ in range(config.GAS_CALIBRATION_SAMPLES):
            mq135_samples.append(self.adc.read(config.ADC_CHANNELS["mq135"]))
            mq5_samples.append(self.adc.read(config.ADC_CHANNELS["mq5"]))
            time.sleep(0.05)
        self._mq135_baseline = max(1, sum(mq135_samples) // len(mq135_samples))
        self._mq5_baseline = max(1, sum(mq5_samples) // len(mq5_samples))
        log.info("Gas baselines: MQ135=%d  MQ5=%d",
                 self._mq135_baseline, self._mq5_baseline)

    # --------------------------------------------------------- ADC reading
    def _read_adc_once(self):
        """Read all analog channels, smooth, convert to engineering units."""
        raw = {}
        for key, ch in config.ADC_CHANNELS.items():
            val = self.adc.read(ch)
            self._buffers[key].append(val)
            raw[key] = sum(self._buffers[key]) / len(self._buffers[key])

        # Gas -> 0..100% above baseline.
        mq135_pct = self._gas_to_pct(raw["mq135"], self._mq135_baseline)
        mq5_pct = self._gas_to_pct(raw["mq5"], self._mq5_baseline)

        # LM35: V = counts * Vref / fullscale ; T = V * 100 (10 mV/degC).
        lm35_v = raw["lm35"] * config.ADC_VREF / (config.ADC_MAX_COUNTS + 1)
        temp_c = lm35_v * 100.0

        # Battery via divider.
        batt_v = (raw["battery"] * config.ADC_VREF
                  / (config.ADC_MAX_COUNTS + 1)) * config.BATTERY_DIVIDER_RATIO
        batt_pct = self._battery_pct(batt_v)

        reading = {
            "mq135_pct": round(mq135_pct, 1),
            "mq5_pct": round(mq5_pct, 1),
            "temperature_c": round(temp_c, 1),
            "battery_v": round(batt_v, 2),
            "battery_pct": round(batt_pct, 1),
            "distances": self.read_all_distances(),
            "timestamp": time.time(),
        }
        with self._lock:
            self._latest = reading
        return reading

    @staticmethod
    def _gas_to_pct(value, baseline):
        span = max(1.0, config.GAS_FULLSCALE_COUNTS - baseline)
        pct = (value - baseline) / span * 100.0
        return max(0.0, min(100.0, pct))

    @staticmethod
    def _battery_pct(volts):
        span = config.BATTERY_FULL_V - config.BATTERY_EMPTY_V
        pct = (volts - config.BATTERY_EMPTY_V) / span * 100.0
        return max(0.0, min(100.0, pct))

    # --------------------------------------------------------- ultrasonic
    def read_distance(self, name):
        """
        Single HC-SR04 measurement in cm. Returns ULTRASONIC_MAX_CM when no
        echo is seen (timeout / out of range).
        distance = pulse_duration * 34300 / 2
        """
        p = self.ultra_pins[name]
        trig, echo = p["trig"], p["echo"]

        if self.gpio.simulated:
            return self._sim_distance(name)

        try:
            # 10 us trigger pulse.
            self.gpio.write(trig, 0)
            time.sleep(2e-6)
            self.gpio.write(trig, 1)
            time.sleep(10e-6)
            self.gpio.write(trig, 0)

            # Wait for echo rising edge.
            t0 = time.time()
            start = t0
            while self.gpio.read(echo) == 0:
                start = time.time()
                if start - t0 > config.ULTRASONIC_TIMEOUT_S:
                    return config.ULTRASONIC_MAX_CM
            # Wait for echo falling edge.
            t1 = time.time()
            stop = t1
            while self.gpio.read(echo) == 1:
                stop = time.time()
                if stop - t1 > config.ULTRASONIC_TIMEOUT_S:
                    return config.ULTRASONIC_MAX_CM

            duration = stop - start
            dist = duration * config.SOUND_SPEED_CM_PER_S / 2.0
            return min(config.ULTRASONIC_MAX_CM, max(0.0, round(dist, 1)))
        except Exception as exc:  # noqa: BLE001
            log.error("Ultrasonic %s read failed: %s", name, exc)
            return config.ULTRASONIC_MAX_CM

    def read_all_distances(self):
        """Sequentially ping all sensors (spaced out to avoid cross-talk)."""
        out = {}
        for name in self.ultra_pins:
            out[name] = self.read_distance(name)
            if not self.gpio.simulated:
                time.sleep(config.ULTRASONIC_SETTLE_S)
        return out

    def _sim_distance(self, name):
        # Gentle oscillation so the autonomous logic + UI can be exercised.
        base = {"front_left": 80, "front_center": 120,
                "front_right": 95, "rear_center": 150}.get(name, 100)
        t = int(time.time() * 2)
        return float(max(10, base - (t * 7 + hash(name)) % 90))

    # -------------------------------------------------------------- servo
    def _servo_to_angle(self, angle):
        angle = max(0, min(config.SERVO_RANGE_DEG, angle))
        span = config.SERVO_MAX_PULSE_US - config.SERVO_MIN_PULSE_US
        pulse = config.SERVO_MIN_PULSE_US + (angle / config.SERVO_RANGE_DEG) * span
        self.gpio.set_servo_pulse(config.SERVO_PIN, pulse)

    def release_firstaid(self):
        """
        Open the latch (90 deg), hold, return to closed (0 deg). Logs the event
        with a timestamp. Serialised so two clicks can't fight the servo.
        Runs synchronously but is quick (~1 s); callers may thread it.
        """
        with self._servo_lock:
            log.info("First-aid compartment RELEASE commanded")
            self._servo_to_angle(config.SERVO_RELEASED_DEG)
            time.sleep(config.SERVO_RELEASE_HOLD_S)
            self._servo_to_angle(config.SERVO_CLOSED_DEG)
            time.sleep(0.3)
            # Stop sending pulses so an unloaded SG90 doesn't jitter/buzz.
            self.gpio.set_servo_pulse(config.SERVO_PIN, 0)
            self._log_firstaid_event()
        return True

    @staticmethod
    def _log_firstaid_event():
        stamp = time.strftime("%Y-%m-%d %H:%M:%S")
        try:
            with open(config.FIRSTAID_LOG_FILE, "a", encoding="utf-8") as fh:
                fh.write(f"{stamp}  FIRST-AID compartment released\n")
        except OSError as exc:
            log.warning("Could not write first-aid log: %s", exc)

    # ------------------------------------------------------- thread control
    def start(self):
        """Kick off the background ADC refresh loop."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="sensor-loop",
                                        daemon=True)
        self._thread.start()
        log.info("Sensor manager thread started")

    def _loop(self):
        while self._running:
            try:
                self._read_adc_once()
            except Exception as exc:  # noqa: BLE001
                log.exception("Sensor loop error: %s", exc)
            time.sleep(config.SENSOR_READ_PERIOD_S)

    def get_latest(self):
        with self._lock:
            return dict(self._latest)

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)

    def shutdown(self):
        self.stop()
        try:
            self.gpio.set_servo_pulse(config.SERVO_PIN, 0)
        except Exception:  # noqa: BLE001
            pass
        self.adc.close()
        log.info("Sensor manager shut down")
