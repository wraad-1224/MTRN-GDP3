"""
=== gpio_backend.py ===

Thin GPIO abstraction shared by mdd10a_driver.py and sensor_manager.py.

Why an abstraction layer?
  * The Raspberry Pi 5 uses the new RP1 I/O chip. Legacy RPi.GPIO does not work
    there; `lgpio` (and pigpio builds with Pi-5 support) do.
  * pigpio gives us hardware-timed PWM (rock-solid 20 kHz) and clean servo
    pulses, which the MDD10A and SG90 both want.
  * For laptop development we need a pure-software simulation (TEST_MODE) so the
    whole stack -- web UI included -- runs with no hardware attached.

This module exposes ONE class, `GPIO`, with a uniform API regardless of which
real backend (or the simulator) is active:

    gpio = GPIO()                       # auto-selects a backend
    gpio.setup_output(pin)
    gpio.setup_input(pin, pull="down")
    gpio.write(pin, 1)
    gpio.read(pin) -> 0/1
    gpio.start_pwm(pin, freq_hz, duty_pct)
    gpio.set_pwm_duty(pin, duty_pct)
    gpio.set_servo_pulse(pin, microseconds)   # 0 = off
    gpio.cleanup()
    gpio.backend_name -> str
    gpio.simulated    -> bool
"""

import time
import logging

import config

log = logging.getLogger("rover.gpio")


def _try_import(name):
    try:
        if name == "pigpio":
            import pigpio
            return pigpio
        if name == "lgpio":
            import lgpio
            return lgpio
        if name == "RPi.GPIO":
            import RPi.GPIO as RPiGPIO
            return RPiGPIO
    except Exception as exc:  # noqa: BLE001 - any import/runtime failure -> skip
        log.debug("Backend %s unavailable: %s", name, exc)
    return None


class GPIO:
    """Uniform GPIO facade. Picks the best available backend automatically."""

    def __init__(self, force_simulation=None):
        self.backend_name = "simulation"
        self.simulated = True
        self._mod = None
        self._handle = None              # lgpio chip handle / pigpio.pi()
        self._pwm_objs = {}              # pin -> backend pwm object (RPi.GPIO)
        self._sim_state = {}             # pin -> {"value", "duty", "servo_us"}

        if force_simulation is None:
            force_simulation = getattr(config, "TEST_MODE", False)

        if force_simulation:
            log.warning("GPIO running in SIMULATION mode (TEST_MODE).")
            return

        for name in config.GPIO_BACKEND_PREFERENCE:
            mod = _try_import(name)
            if mod is None:
                continue
            try:
                self._init_backend(name, mod)
                self.backend_name = name
                self.simulated = False
                log.info("GPIO backend initialised: %s", name)
                return
            except Exception as exc:  # noqa: BLE001
                log.warning("Backend %s failed to init: %s", name, exc)

        log.error("No real GPIO backend available -> falling back to SIMULATION")

    # ------------------------------------------------------------------ init
    def _init_backend(self, name, mod):
        self._mod = mod
        if name == "pigpio":
            pi = mod.pi()                       # connects to local pigpiod
            if not pi.connected:
                raise RuntimeError("pigpiod not running (sudo pigpiod)")
            self._handle = pi
        elif name == "lgpio":
            self._handle = mod.gpiochip_open(0)
        elif name == "RPi.GPIO":
            mod.setmode(mod.BCM)
            mod.setwarnings(False)

    # ---------------------------------------------------------------- output
    def setup_output(self, pin, initial=0):
        if self.simulated:
            self._sim_state[pin] = {"value": initial, "duty": 0, "servo_us": 0}
            return
        if self.backend_name == "pigpio":
            self._handle.set_mode(pin, self._mod.OUTPUT)
            self._handle.write(pin, initial)
        elif self.backend_name == "lgpio":
            self._mod.gpio_claim_output(self._handle, pin, initial)
        elif self.backend_name == "RPi.GPIO":
            self._mod.setup(pin, self._mod.OUT, initial=initial)

    def setup_input(self, pin, pull="down"):
        if self.simulated:
            self._sim_state[pin] = {"value": 0, "duty": 0, "servo_us": 0}
            return
        if self.backend_name == "pigpio":
            self._handle.set_mode(pin, self._mod.INPUT)
            pud = {"down": self._mod.PUD_DOWN, "up": self._mod.PUD_UP,
                   "none": self._mod.PUD_OFF}[pull]
            self._handle.set_pull_up_down(pin, pud)
        elif self.backend_name == "lgpio":
            flags = 0
            if pull == "down":
                flags = self._mod.SET_PULL_DOWN
            elif pull == "up":
                flags = self._mod.SET_PULL_UP
            self._mod.gpio_claim_input(self._handle, pin, flags)
        elif self.backend_name == "RPi.GPIO":
            pud = {"down": self._mod.PUD_DOWN, "up": self._mod.PUD_UP,
                   "none": self._mod.PUD_OFF}[pull]
            self._mod.setup(pin, self._mod.IN, pull_up_down=pud)

    # ----------------------------------------------------------- digital I/O
    def write(self, pin, value):
        value = 1 if value else 0
        if self.simulated:
            self._sim_state.setdefault(pin, {}).update(value=value)
            return
        if self.backend_name == "pigpio":
            self._handle.write(pin, value)
        elif self.backend_name == "lgpio":
            self._mod.gpio_write(self._handle, pin, value)
        elif self.backend_name == "RPi.GPIO":
            self._mod.output(pin, value)

    def read(self, pin):
        if self.simulated:
            return self._sim_state.get(pin, {}).get("value", 0)
        if self.backend_name == "pigpio":
            return self._handle.read(pin)
        if self.backend_name == "lgpio":
            return self._mod.gpio_read(self._handle, pin)
        if self.backend_name == "RPi.GPIO":
            return self._mod.input(pin)
        return 0

    # --------------------------------------------------------------- PWM API
    def start_pwm(self, pin, freq_hz, duty_pct):
        """Configure and start PWM on `pin`. duty_pct 0..100."""
        if self.simulated:
            self._sim_state.setdefault(pin, {}).update(duty=duty_pct)
            return
        if self.backend_name == "pigpio":
            # pigpio hardware PWM: duty is 0..1e6
            self._handle.hardware_PWM(pin, int(freq_hz),
                                      int(self._clamp_duty(duty_pct) * 10_000))
        elif self.backend_name == "lgpio":
            self._mod.tx_pwm(self._handle, pin, freq_hz,
                             self._clamp_duty(duty_pct))
        elif self.backend_name == "RPi.GPIO":
            p = self._mod.PWM(pin, freq_hz)
            p.start(self._clamp_duty(duty_pct))
            self._pwm_objs[pin] = p

    def set_pwm_duty(self, pin, duty_pct):
        duty_pct = self._clamp_duty(duty_pct)
        if self.simulated:
            self._sim_state.setdefault(pin, {}).update(duty=duty_pct)
            return
        if self.backend_name == "pigpio":
            self._handle.hardware_PWM(pin, int(config.PWM_FREQUENCY_HZ),
                                      int(duty_pct * 10_000))
        elif self.backend_name == "lgpio":
            self._mod.tx_pwm(self._handle, pin, config.PWM_FREQUENCY_HZ, duty_pct)
        elif self.backend_name == "RPi.GPIO":
            p = self._pwm_objs.get(pin)
            if p is None:
                self.start_pwm(pin, config.PWM_FREQUENCY_HZ, duty_pct)
            else:
                p.ChangeDutyCycle(duty_pct)

    # ------------------------------------------------------------- Servo API
    def set_servo_pulse(self, pin, microseconds):
        """Drive a servo. microseconds in [500..2500]; 0 turns the signal off."""
        if self.simulated:
            self._sim_state.setdefault(pin, {}).update(servo_us=microseconds)
            return
        if self.backend_name == "pigpio":
            self._handle.set_servo_pulsewidth(pin, int(microseconds))
        elif self.backend_name == "lgpio":
            # lgpio servo via tx_servo (period 20ms). 0 stops pulses.
            if microseconds <= 0:
                self._mod.tx_pwm(self._handle, pin, 50, 0)
            else:
                duty = (microseconds / 20_000.0) * 100.0   # 20 ms frame
                self._mod.tx_servo(self._handle, pin, int(microseconds))
        elif self.backend_name == "RPi.GPIO":
            # software servo on 50 Hz
            p = self._pwm_objs.get(("servo", pin))
            if p is None:
                p = self._mod.PWM(pin, 50)
                p.start(0)
                self._pwm_objs[("servo", pin)] = p
            if microseconds <= 0:
                p.ChangeDutyCycle(0)
            else:
                p.ChangeDutyCycle((microseconds / 20_000.0) * 100.0)

    # ----------------------------------------------------------- bookkeeping
    @staticmethod
    def _clamp_duty(duty):
        return max(0.0, min(100.0, float(duty)))

    def get_sim_state(self):
        """Return a copy of the simulated pin state (debug / dashboards)."""
        return {p: dict(s) for p, s in self._sim_state.items()}

    def cleanup(self):
        try:
            if self.simulated:
                self._sim_state.clear()
                return
            if self.backend_name == "pigpio":
                self._handle.stop()
            elif self.backend_name == "lgpio":
                self._mod.gpiochip_close(self._handle)
            elif self.backend_name == "RPi.GPIO":
                for obj in self._pwm_objs.values():
                    try:
                        obj.stop()
                    except Exception:  # noqa: BLE001
                        pass
                self._mod.cleanup()
        except Exception as exc:  # noqa: BLE001
            log.warning("GPIO cleanup error: %s", exc)
