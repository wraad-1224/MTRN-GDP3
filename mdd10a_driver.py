"""
=== mdd10a_driver.py ===

Cytron MDD10A V2 dual-channel motor-driver control for the 4WD rover.

------------------------------------------------------------------------------
MDD10A V2 CONTROL NOTES (read before editing)
------------------------------------------------------------------------------
Each MDD10A V2 board drives two brushed DC channels (A and B). Per channel:

    DIR : direction. HIGH = forward, LOW = reverse.
    PWM : speed. A PWM signal whose DUTY CYCLE sets the average motor voltage.
          The board is happy up to ~20 kHz; we use exactly 20 kHz so the
          switching is above human hearing (no audible whine) and the current
          ripple through the RS550 motors stays low.
    ENA : enable. Tied permanently to 5V in this build, so software never
          touches it -- the channel is always enabled and we gate movement
          purely through the PWM duty cycle.

CRITICAL TIMING:
  * Set the DIR pin to the desired level *before* you raise the PWM duty.
    Changing DIR while the bridge is conducting current causes a brief
    shoot-through / large reverse-EMF spike. We therefore:
        1. drop PWM to 0,
        2. set the new DIR level,
        3. wait DIR_SETTLE_TIME_S (10 ms) for the gate drivers to settle,
        4. ramp PWM to the new duty.
    The settle wait only happens on an *actual direction change* so steady-state
    speed updates stay fast (the 20 Hz command loop is unaffected).

WHEEL COORDINATION:
  * Left side  = front_left + rear_left  -> always identical command.
  * Right side = front_right + rear_right -> always identical command.
  This is enforced in `set_left_right()`, which is the normal entry point.

SAFETY:
  * `emergency_stop()` is thread-safe and idempotent. Once latched, every speed
    command is ignored until `reset_emergency()` is called.
  * Thermal de-rate and gas speed-limit are applied as a global max-duty cap.
  * Optional software current limiting scales duty down if an estimated /
    measured channel current exceeds CURRENT_LIMIT_A.
"""

import time
import threading
import logging

import config
from gpio_backend import GPIO

log = logging.getLogger("rover.motors")


class MDD10ADriver:
    """Controls the four rover motors across two MDD10A V2 boards."""

    def __init__(self, gpio=None):
        self.gpio = gpio or GPIO()
        self.lock = threading.RLock()

        self.motor_pins = config.get_motor_pins()

        # Cached per-motor state so we only touch DIR when it actually changes.
        # name -> {"dir": int, "duty": float}
        self._state = {name: {"dir": config.DIR_FORWARD, "duty": 0.0}
                       for name in self.motor_pins}

        self._emergency = False
        self._max_duty_cap = float(config.MOTOR_MAX_DUTY)   # dynamic safety cap
        self._derate_thermal = 1.0     # 1.0 or THERMAL_DERATE_FACTOR
        self._speed_limit = float(config.MOTOR_MAX_DUTY)    # gas/safety speed cap
        self._motors_disabled = False  # hard cut (thermal cutoff)

        self.last_left = 0.0
        self.last_right = 0.0

        self._init_pins()

    # ------------------------------------------------------------- init
    def _init_pins(self):
        """Set up all DIR + PWM pins. DIR low (forward) and PWM 0 to start."""
        with self.lock:
            for name, p in self.motor_pins.items():
                # DIR pin first, default forward (LOW per spec -> use DIR_FORWARD)
                self.gpio.setup_output(p["dir"], initial=config.DIR_FORWARD)
                # PWM pin starts at 0% duty (motor stationary)
                self.gpio.setup_output(p["pwm"], initial=0)
                self.gpio.start_pwm(p["pwm"], config.PWM_FREQUENCY_HZ, 0)
            log.info("MDD10A pins initialised on backend '%s' (sim=%s)",
                     self.gpio.backend_name, self.gpio.simulated)

    # -------------------------------------------------- public movement API
    def set_left_right(self, left_speed, right_speed):
        """
        Apply a coordinated command. `left_speed`/`right_speed` are -100..100.
        Both left motors get left_speed; both right motors get right_speed.
        Returns the actually-applied (left, right) after all safety caps.
        """
        with self.lock:
            if self._emergency or self._motors_disabled:
                self._all_pwm_zero()
                self.last_left = self.last_right = 0.0
                return 0.0, 0.0

            left = self._clamp(left_speed)
            right = self._clamp(right_speed)

            applied_left = self._apply_motor("front_left", left)
            self._apply_motor("rear_left", left)
            applied_right = self._apply_motor("front_right", right)
            self._apply_motor("rear_right", right)

            self.last_left = applied_left
            self.last_right = applied_right
            return applied_left, applied_right

    def drive(self, forward_speed, turn_speed):
        """
        Differential-steering convenience wrapper.
          left  = forward + turn
          right = forward - turn
        (turn > 0 -> turn right).
        """
        left = self._clamp(forward_speed + turn_speed)
        right = self._clamp(forward_speed - turn_speed)
        return self.set_left_right(left, right)

    def stop(self):
        """Normal (non-emergency) stop: zero all PWM, keep DIR as-is."""
        with self.lock:
            self._all_pwm_zero()
            self.last_left = self.last_right = 0.0

    # ---------------------------------------------------- per-motor control
    def _apply_motor(self, name, speed):
        """
        Apply a signed speed to one motor with all active caps. Handles the
        DIR-before-PWM timing on a direction change. Returns the signed duty
        actually applied (sign reflects direction, magnitude is post-cap %).
        """
        p = self.motor_pins[name]
        st = self._state[name]

        direction = config.DIR_FORWARD if speed >= 0 else config.DIR_REVERSE
        magnitude = abs(speed)

        # Compose the active maximum duty from every cap.
        cap = min(self._max_duty_cap,
                  self._speed_limit,
                  config.MOTOR_MAX_DUTY * self._derate_thermal)
        duty = min(magnitude, cap)

        # Optional software current limiting.
        duty = self._current_limit(name, duty)

        # --- Direction change handling (MDD10A timing) ---
        if direction != st["dir"]:
            # 1) collapse PWM so the bridge is not conducting
            self.gpio.set_pwm_duty(p["pwm"], 0)
            # 2) flip DIR
            self.gpio.write(p["dir"], direction)
            # 3) let the gate drivers settle (10 ms) before re-energising
            time.sleep(config.DIR_SETTLE_TIME_S)
            st["dir"] = direction

        # 4) set the new duty
        self.gpio.set_pwm_duty(p["pwm"], duty)
        st["duty"] = duty

        return duty if direction == config.DIR_FORWARD else -duty

    def _current_limit(self, name, duty):
        """
        Reduce duty if the (measured or estimated) channel current exceeds the
        limit. With CURRENT_SENSE_ENABLED we'd read the MDD10A CS pin via the
        ADC; without it we make a crude estimate from duty cycle.
        """
        if duty <= 0:
            return duty
        est_current = self.estimate_current(duty)
        if est_current > config.CURRENT_LIMIT_A:
            scaled = duty * (config.CURRENT_LIMIT_A / est_current)
            log.debug("Current limit on %s: est %.1fA -> duty %.0f%%->%.0f%%",
                      name, est_current, duty, scaled)
            return scaled
        return duty

    @staticmethod
    def estimate_current(duty):
        """
        Very rough open-loop current estimate for software limiting when no
        current-sense is wired: assume current scales with duty up to stall.
        Replace with a real CS-pin reading when CURRENT_SENSE_ENABLED.
        """
        return (duty / 100.0) * config.MOTOR_STALL_CURRENT_A * 0.35

    # ------------------------------------------------------------ safety API
    def emergency_stop(self):
        """Latch emergency stop. Thread-safe, callable from any thread."""
        with self.lock:
            self._emergency = True
            self._all_pwm_zero()
            # Drive DIR pins to a known-safe LOW state.
            for name, p in self.motor_pins.items():
                self.gpio.write(p["dir"], config.DIR_REVERSE)  # LOW
                self._state[name]["dir"] = config.DIR_REVERSE
            self.last_left = self.last_right = 0.0
        log.critical("EMERGENCY STOP engaged - motor commands ignored until reset")

    def reset_emergency(self):
        """Clear the emergency latch (operator-initiated)."""
        with self.lock:
            self._emergency = False
        log.warning("Emergency stop cleared")

    @property
    def emergency_active(self):
        return self._emergency

    def set_thermal_derate(self, hot):
        """Reduce max PWM by 50% when `hot` (temp > derate threshold)."""
        with self.lock:
            self._derate_thermal = config.THERMAL_DERATE_FACTOR if hot else 1.0

    def set_motors_disabled(self, disabled):
        """Hard cut used by the temperature CUTOFF safety (>60 C)."""
        with self.lock:
            self._motors_disabled = disabled
            if disabled:
                self._all_pwm_zero()
        if disabled:
            log.critical("Motors DISABLED (thermal cutoff)")

    def set_speed_limit(self, limit_pct):
        """Cap maximum speed (used by the gas alarm -> 20%)."""
        with self.lock:
            self._speed_limit = max(0.0, min(float(config.MOTOR_MAX_DUTY),
                                             float(limit_pct)))

    def clear_speed_limit(self):
        with self.lock:
            self._speed_limit = float(config.MOTOR_MAX_DUTY)

    # --------------------------------------------------------------- helpers
    def _all_pwm_zero(self):
        for name, p in self.motor_pins.items():
            self.gpio.set_pwm_duty(p["pwm"], 0)
            self._state[name]["duty"] = 0.0

    @staticmethod
    def _clamp(v):
        return max(-100.0, min(100.0, float(v)))

    def get_status(self):
        """Snapshot for the dashboard."""
        with self.lock:
            return {
                "left": round(self.last_left, 1),
                "right": round(self.last_right, 1),
                "emergency": self._emergency,
                "motors_disabled": self._motors_disabled,
                "speed_limit": self._speed_limit,
                "thermal_derate": self._derate_thermal,
                "backend": self.gpio.backend_name,
                "simulated": self.gpio.simulated,
            }

    def shutdown(self):
        """Stop motors and release GPIO. Safe to call multiple times."""
        try:
            self.emergency_stop()
        finally:
            self.gpio.cleanup()
        log.info("MDD10A driver shut down")
