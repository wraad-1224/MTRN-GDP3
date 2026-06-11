"""
=== obstacle_avoidance.py ===

Reactive obstacle-avoidance behaviour for the rover's AUTONOMOUS mode.

It reads the four HC-SR04 distances from the SensorManager and commands the
MDD10A driver directly using the priority logic from the spec:

    1. front_center < 30 cm  -> STOP, then turn toward whichever side
                                (front_left vs front_right) has more clearance.
    2. front_left < 25 and front_right >= 25      -> turn RIGHT
    3. front_right < 25 and front_left >= 25      -> turn LEFT
    4. both front_left and front_right < 25 but
       front_center > 30                          -> REVERSE slowly
    5. otherwise                                  -> FORWARD at cruise speed

Reverse guard: while reversing, if rear_center < 30 cm -> STOP.

The class runs its own loop thread at AUTO_LOOP_RATE_HZ. It only drives the
motors while `enabled` is True; the main app flips that with set_enabled().
Joystick input is ignored by the app whenever autonomous mode is on, so there
is no contention over the motor driver.
"""

import time
import threading
import logging

import config

log = logging.getLogger("rover.auto")


class ObstacleAvoider:
    def __init__(self, motor_driver, sensor_manager):
        self.motors = motor_driver
        self.sensors = sensor_manager

        self._enabled = False
        self._running = False
        self._thread = None
        self._lock = threading.Lock()

        self.last_action = "idle"
        self._last_drive_was_reverse = False

    # --------------------------------------------------------------- control
    def set_enabled(self, enabled):
        """Enable/disable autonomous driving. Disabling stops the motors."""
        with self._lock:
            self._enabled = bool(enabled)
        if not enabled:
            self.motors.stop()
            self.last_action = "idle"
        log.info("Autonomous mode %s", "ENABLED" if enabled else "disabled")

    @property
    def enabled(self):
        return self._enabled

    # ----------------------------------------------------------------- loop
    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="auto-loop",
                                        daemon=True)
        self._thread.start()
        log.info("Obstacle-avoidance thread started")

    def _loop(self):
        period = 1.0 / config.AUTO_LOOP_RATE_HZ
        while self._running:
            try:
                if self._enabled and not self.motors.emergency_active:
                    self.step()
            except Exception as exc:  # noqa: BLE001
                log.exception("Autonomous loop error: %s", exc)
                self.motors.stop()
            time.sleep(period)

    # -------------------------------------------------------- decision logic
    def step(self):
        """Run one sense-decide-act cycle. Public so it can be unit-tested."""
        d = self.sensors.get_latest().get("distances", {})
        fl = d.get("front_left", config.ULTRASONIC_MAX_CM)
        fc = d.get("front_center", config.ULTRASONIC_MAX_CM)
        fr = d.get("front_right", config.ULTRASONIC_MAX_CM)
        rear = d.get("rear_center", config.ULTRASONIC_MAX_CM)

        action, forward, turn = self._decide(fl, fc, fr, rear)

        self._last_drive_was_reverse = forward < 0
        self.last_action = action
        self.motors.drive(forward, turn)
        return action, forward, turn

    def _decide(self, fl, fc, fr, rear):
        """
        Pure decision function -> (action_name, forward_speed, turn_speed).
        turn > 0 turns right, turn < 0 turns left (matches MDD10A.drive()).
        Separated out so it is trivially unit-testable with no hardware.
        """
        fwd = config.AUTO_FORWARD_SPEED
        turn_spd = config.AUTO_TURN_SPEED
        rev = config.AUTO_REVERSE_SPEED

        # 1) Front-center blocked: stop and pivot toward the bigger gap.
        if fc < config.AUTO_FRONT_STOP_CM:
            if fl >= fr:
                return "turn_left_clearance", 0, -turn_spd
            return "turn_right_clearance", 0, turn_spd

        # 4) Both sides blocked (but center open enough): back off slowly.
        if fl < config.AUTO_SIDE_TURN_CM and fr < config.AUTO_SIDE_TURN_CM:
            if rear < config.AUTO_REAR_STOP_CM:
                return "blocked_all_stop", 0, 0      # rear guard
            return "reverse", -rev, 0

        # 2) Left side blocked, right clear -> turn right.
        if fl < config.AUTO_SIDE_TURN_CM <= fr:
            return "turn_right", fwd * 0.4, turn_spd

        # 3) Right side blocked, left clear -> turn left.
        if fr < config.AUTO_SIDE_TURN_CM <= fl:
            return "turn_left", fwd * 0.4, -turn_spd

        # 5) Clear ahead -> cruise.
        return "forward", fwd, 0

    # --------------------------------------------------------------- status
    def get_status(self):
        return {
            "enabled": self._enabled,
            "last_action": self.last_action,
            "reversing": self._last_drive_was_reverse,
        }

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
