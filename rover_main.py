#!/usr/bin/env python3
"""
=== rover_main.py ===

Main application for the 4WD Emergency Response Rover.

Responsibilities
----------------
* Build the hardware stack: GPIO backend -> MDD10A driver, SensorManager,
  ObstacleAvoider.
* Serve the web dashboard (Flask) and the realtime control channel (Socket.IO).
* Run the safety supervisor: watchdog, thermal cutoff/derate, gas speed-limit.
* Broadcast sensor_update (2 Hz) and motor_status (10 Hz) to all clients.

Threads
-------
  sensor-loop        (SensorManager)     ADC refresh @ 2 Hz
  auto-loop          (ObstacleAvoider)   autonomous driving @ 10 Hz
  safety-supervisor  (here)              watchdog + safety @ 10 Hz
  broadcaster        (here)              push sensor/motor data to clients
  socketio/eventlet  (Flask-SocketIO)    web + websocket

Run:
    python3 rover_main.py
    TEST_MODE: set config.TEST_MODE=True (or no hardware present) to simulate.
"""

import os
import sys
import time
import signal
import logging
import threading
from logging.handlers import RotatingFileHandler

# eventlet must be monkey-patched before importing the rest of the stack so
# Socket.IO's async I/O cooperates with our background threads.
try:
    import eventlet
    eventlet.monkey_patch()
    _ASYNC_MODE = "eventlet"
except Exception:  # noqa: BLE001
    _ASYNC_MODE = "threading"

from flask import Flask, render_template, jsonify, request
from flask_socketio import SocketIO, emit

import config
from gpio_backend import GPIO
from mdd10a_driver import MDD10ADriver
from sensor_manager import SensorManager
from obstacle_avoidance import ObstacleAvoider


# ---------------------------------------------------------------------------
# Logging (rotating file + console)
# ---------------------------------------------------------------------------
def setup_logging():
    logger = logging.getLogger("rover")
    logger.setLevel(logging.INFO)
    fmt = logging.Formatter(
        "%(asctime)s %(levelname)-8s [%(name)s] %(message)s")

    # File handler with rotation; fall back to local file if /var/log denied.
    path = config.LOG_FILE
    try:
        fh = RotatingFileHandler(path, maxBytes=config.LOG_MAX_BYTES,
                                 backupCount=config.LOG_BACKUP_COUNT)
    except (OSError, PermissionError):
        path = config.LOG_FALLBACK_FILE
        fh = RotatingFileHandler(path, maxBytes=config.LOG_MAX_BYTES,
                                 backupCount=config.LOG_BACKUP_COUNT)
    fh.setFormatter(fmt)
    logger.addHandler(fh)

    ch = logging.StreamHandler(sys.stdout)
    ch.setFormatter(fmt)
    logger.addHandler(ch)

    logger.info("Logging to %s", path)
    return logger


log = setup_logging()


# ---------------------------------------------------------------------------
# Rover controller: owns hardware + safety supervisor
# ---------------------------------------------------------------------------
class RoverController:
    def __init__(self, socketio):
        self.socketio = socketio

        # Single shared GPIO backend across motors + sensors.
        self.gpio = GPIO()
        self.motors = MDD10ADriver(gpio=self.gpio)
        self.sensors = SensorManager(gpio=self.gpio)
        self.auto = ObstacleAvoider(self.motors, self.sensors)

        self._last_command_time = time.time()
        self._last_command_label = "none"
        self._start_time = time.time()
        self._connected_clients = 0
        self._cmd_lock = threading.Lock()
        self._running = False
        self._threads = []

        # Latched safety state (for the dashboard banner).
        self.safety = {
            "watchdog_stopped": False,
            "thermal_cutoff": False,
            "thermal_derate": False,
            "gas_alarm": False,
        }

    # ------------------------------------------------------------ lifecycle
    def start(self):
        # Pin conflict check -- log loudly, do not start motors blindly.
        conflicts = config.validate_pin_assignments()
        if conflicts:
            for c in conflicts:
                log.critical("PIN CONFLICT: %s", c)
            log.critical("Resolve wiring or set USE_SAFE_PINMAP=True. "
                         "Running anyway (simulation-safe).")

        # Calibrate gas baselines in clean air, then start loops.
        try:
            self.sensors.calibrate_gas_baseline()
        except Exception as exc:  # noqa: BLE001
            log.warning("Gas calibration skipped: %s", exc)

        self.sensors.start()
        self.auto.start()

        self._running = True
        self._spawn(self._safety_loop, "safety-supervisor")
        self._spawn(self._broadcast_loop, "broadcaster")
        log.info("RoverController started")

    def _spawn(self, target, name):
        t = threading.Thread(target=target, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    # --------------------------------------------------------- command path
    def feed_watchdog(self, label=None):
        with self._cmd_lock:
            self._last_command_time = time.time()
            if label:
                self._last_command_label = label

    def handle_joystick(self, forward, turn):
        """
        Manual joystick command. Ignored when autonomous mode is on, when
        emergency is latched, or when motors are disabled by a safety cutoff.
        """
        self.feed_watchdog("joystick")
        if self.auto.enabled or self.motors.emergency_active:
            return
        forward = self._deadzone(forward)
        turn = self._deadzone(turn)
        self.motors.drive(forward, turn)

    @staticmethod
    def _deadzone(v):
        return 0.0 if abs(v) < config.JOYSTICK_DEADZONE_PCT else float(v)

    def emergency_stop(self):
        self.motors.emergency_stop()
        self.auto.set_enabled(False)

    def reset_emergency(self):
        self.motors.reset_emergency()

    def toggle_autonomous(self, enabled):
        if self.motors.emergency_active and enabled:
            log.warning("Cannot enable autonomous while emergency latched")
            return False
        self.auto.set_enabled(enabled)
        self.feed_watchdog()
        return True

    def release_firstaid(self):
        # Servo move blocks ~1s; run off the request thread.
        self._spawn(self.sensors.release_firstaid, "firstaid-release")

    # --------------------------------------------------------- safety loop
    def _safety_loop(self):
        """Watchdog + thermal + gas supervision @ 10 Hz."""
        period = 0.1
        while self._running:
            try:
                self._check_watchdog()
                self._check_thermal_and_gas()
            except Exception as exc:  # noqa: BLE001
                log.exception("Safety loop error: %s", exc)
            time.sleep(period)

    def _check_watchdog(self):
        with self._cmd_lock:
            silent = time.time() - self._last_command_time
        # In autonomous mode the rover drives itself, so the watchdog only
        # guards MANUAL operation (a dropped client must not leave it running).
        if self.auto.enabled:
            self.safety["watchdog_stopped"] = False
            return
        if silent > config.WATCHDOG_TIMEOUT_S:
            if not self.safety["watchdog_stopped"]:
                log.warning("Watchdog: no command for %.1fs -> stopping motors",
                            silent)
                self._emit("alert", {"level": "warn",
                                     "msg": "Watchdog stop (no commands)"})
            self.safety["watchdog_stopped"] = True
            self.motors.stop()
        else:
            self.safety["watchdog_stopped"] = False

    def _check_thermal_and_gas(self):
        s = self.sensors.get_latest()
        temp = s.get("temperature_c", 0.0)
        mq5 = s.get("mq5_pct", 0.0)
        mq135 = s.get("mq135_pct", 0.0)

        # --- Temperature cutoff (>60C): hard-disable motors. ---
        if temp >= config.TEMP_CUTOFF_C:
            if not self.safety["thermal_cutoff"]:
                log.critical("THERMAL CUTOFF: %.1fC >= %.1fC -> motors disabled",
                             temp, config.TEMP_CUTOFF_C)
                self._emit("alert", {"level": "critical",
                                     "msg": f"Thermal cutoff {temp:.0f}C"})
            self.safety["thermal_cutoff"] = True
            self.motors.set_motors_disabled(True)
        else:
            if self.safety["thermal_cutoff"]:
                log.warning("Temperature recovered (%.1fC) -> motors re-enabled",
                            temp)
                self.motors.set_motors_disabled(False)
            self.safety["thermal_cutoff"] = False

        # --- Thermal de-rate (>55C): halve max PWM. ---
        derate = temp >= config.TEMP_THERMAL_DERATE_C
        self.motors.set_thermal_derate(derate)
        self.safety["thermal_derate"] = derate

        # --- Gas alarm: limit speed to 20%. ---
        gas_alarm = (mq5 >= config.GAS_SPEED_LIMIT_MQ5_PCT or
                     mq135 >= config.GAS_SPEED_LIMIT_MQ135_PCT)
        if gas_alarm:
            self.motors.set_speed_limit(config.GAS_REDUCED_MAX_SPEED)
            if not self.safety["gas_alarm"]:
                log.warning("GAS ALARM (MQ5=%.0f%% MQ135=%.0f%%) -> speed<=%.0f%%",
                            mq5, mq135, config.GAS_REDUCED_MAX_SPEED)
                self._emit("alert", {"level": "critical", "msg": "Gas alarm"})
        else:
            self.motors.clear_speed_limit()
        self.safety["gas_alarm"] = gas_alarm

    # --------------------------------------------------------- broadcasting
    def _broadcast_loop(self):
        sensor_period = config.SENSOR_READ_PERIOD_S
        motor_period = 1.0 / config.MOTOR_STATUS_RATE_HZ
        next_sensor = time.time()
        next_system = time.time()
        while self._running:
            now = time.time()
            # motor status @ 10 Hz
            self._emit("motor_status", self.motor_status_payload())
            # sensor update @ 2 Hz
            if now >= next_sensor:
                self._emit("sensor_update", self.sensor_payload())
                next_sensor = now + sensor_period
            # system status @ 1 Hz
            if now >= next_system:
                self._emit("system_status", self.system_status_payload())
                next_system = now + 1.0
            time.sleep(motor_period)

    def _emit(self, event, payload):
        try:
            self.socketio.emit(event, payload)
        except Exception as exc:  # noqa: BLE001
            log.debug("emit %s failed: %s", event, exc)

    # ------------------------------------------------------------- payloads
    def sensor_payload(self):
        s = self.sensors.get_latest()
        return {
            "mq135_pct": s["mq135_pct"],
            "mq5_pct": s["mq5_pct"],
            "temperature_c": s["temperature_c"],
            "battery_v": s["battery_v"],
            "battery_pct": s["battery_pct"],
            "distances": s["distances"],
            "alarms": {
                "mq135": s["mq135_pct"] >= config.MQ135_ALARM_PCT,
                "mq5": s["mq5_pct"] >= config.MQ5_ALARM_PCT,
                "temp": s["temperature_c"] >= config.TEMP_WARN_C,
            },
            "safety": dict(self.safety),
            "timestamp": s["timestamp"],
        }

    def motor_status_payload(self):
        ms = self.motors.get_status()
        ms["autonomous"] = self.auto.get_status()
        return ms

    def status_payload(self):
        """Full REST status."""
        return {
            "motors": self.motors.get_status(),
            "sensors": self.sensors.get_latest(),
            "autonomous": self.auto.get_status(),
            "safety": dict(self.safety),
            "backend": self.gpio.backend_name,
            "simulated": self.gpio.simulated,
        }

    def system_status_payload(self):
        """Host-level diagnostics for the dashboard 'System Status' panel."""
        with self._cmd_lock:
            last_label = self._last_command_label
            last_age = time.time() - self._last_command_time
        return {
            "cpu_temp_c": self._read_cpu_temp(),
            "uptime_s": round(time.time() - self._start_time, 1),
            "uptime_str": self._format_uptime(time.time() - self._start_time),
            "last_command": last_label,
            "last_command_age_s": round(last_age, 1),
            "clients": self._connected_clients,
            "backend": self.gpio.backend_name,
            "simulated": self.gpio.simulated,
        }

    @staticmethod
    def _read_cpu_temp():
        """Raspberry Pi SoC temperature in C (None if unavailable)."""
        try:
            with open("/sys/class/thermal/thermal_zone0/temp",
                      encoding="utf-8") as fh:
                return round(int(fh.read().strip()) / 1000.0, 1)
        except (OSError, ValueError):
            return None

    @staticmethod
    def _format_uptime(seconds):
        seconds = int(seconds)
        h, rem = divmod(seconds, 3600)
        m, s = divmod(rem, 60)
        if h:
            return f"{h}h {m}m {s}s"
        if m:
            return f"{m}m {s}s"
        return f"{s}s"

    def client_connected(self):
        with self._cmd_lock:
            self._connected_clients += 1

    def client_disconnected(self):
        with self._cmd_lock:
            self._connected_clients = max(0, self._connected_clients - 1)

    # ------------------------------------------------------------- shutdown
    def shutdown(self):
        log.info("RoverController shutting down...")
        self._running = False
        try:
            self.auto.stop()
        finally:
            self.motors.shutdown()
            self.sensors.shutdown()
        log.info("RoverController shutdown complete")


# ---------------------------------------------------------------------------
# Flask + Socket.IO wiring
# ---------------------------------------------------------------------------
app = Flask(__name__, template_folder="templates", static_folder="static")
app.config["SECRET_KEY"] = os.environ.get("ROVER_SECRET", "rover-secret-change-me")
socketio = SocketIO(app, cors_allowed_origins="*", async_mode=_ASYNC_MODE)

rover = None  # type: RoverController  # created in main()


# --------------------------------------- HTTP routes
@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/status")
def api_status():
    return jsonify(rover.status_payload())


@app.route("/config", methods=["GET", "POST"])
def config_page():
    """View / update runtime-adjustable thresholds without a restart."""
    if request.method == "POST":
        data = request.get_json(silent=True) or request.form
        results = {}
        for key, value in data.items():
            ok, msg = config.update_runtime_value(key, value)
            results[key] = msg
            if ok:
                log.info("Runtime config: %s", msg)
        return jsonify({"updated": results,
                        "config": config.snapshot_runtime_config()})
    # GET -> simple JSON of current values (the dashboard renders a form).
    return jsonify(config.snapshot_runtime_config())


# --------------------------------------- Socket.IO events
@socketio.on("connect")
def on_connect():
    rover.client_connected()
    log.info("Client CONNECTED: %s (clients=%d)",
             request.sid, rover._connected_clients)
    # Tell this client (and everyone) the connection is live.
    emit("connection_status", {"status": "connected",
                               "clients": rover._connected_clients})
    socketio.emit("connection_status", {"status": "connected",
                                        "clients": rover._connected_clients})
    # Prime the UI with the latest of everything.
    emit("motor_status", rover.motor_status_payload())
    emit("sensor_update", rover.sensor_payload())
    emit("system_status", rover.system_status_payload())
    emit("autonomous_state", {"enabled": rover.auto.enabled, "accepted": True})


@socketio.on("disconnect")
def on_disconnect():
    rover.client_disconnected()
    log.info("Client DISCONNECTED: %s (clients=%d)",
             request.sid, rover._connected_clients)
    socketio.emit("connection_status", {"status": "client_left",
                                        "clients": rover._connected_clients})
    # A vanished manual operator must not leave the rover driving.
    if not rover.auto.enabled:
        rover.motors.stop()


@socketio.on("ping")
def on_ping(data=None):
    """
    Heartbeat. The client sends 'ping' every second with its send-timestamp;
    we echo it straight back as 'pong' so the client can compute round-trip
    latency and detect a dead link (no pong within its own timeout).

    NOTE: the heartbeat deliberately does NOT feed the motion watchdog. The
    watchdog must trip if the *joystick* command stream stops even while the
    socket is still alive (e.g. a stalled control loop), so only real movement
    commands (handle_joystick / autonomous_toggle) reset it.
    """
    emit("pong", data if isinstance(data, dict) else {"t": data})


@socketio.on("joystick")
def on_joystick(data):
    """data = {forward: -100..100, turn: -100..100}."""
    try:
        forward = float(data.get("forward", 0))
        turn = float(data.get("turn", 0))
    except (TypeError, ValueError):
        return
    rover.handle_joystick(forward, turn)


@socketio.on("emergency_stop")
def on_emergency_stop(_data=None):
    rover.emergency_stop()
    emit("alert", {"level": "critical", "msg": "EMERGENCY STOP"}, broadcast=True)
    emit("motor_status", rover.motor_status_payload(), broadcast=True)


@socketio.on("reset_emergency")
def on_reset_emergency(_data=None):
    rover.reset_emergency()
    emit("alert", {"level": "info", "msg": "Emergency cleared"}, broadcast=True)


@socketio.on("release_firstaid")
def on_release_firstaid(_data=None):
    rover.release_firstaid()
    emit("alert", {"level": "info", "msg": "First-aid released"}, broadcast=True)


@socketio.on("autonomous_toggle")
def on_autonomous_toggle(data):
    enabled = bool(data.get("enabled", False)) if isinstance(data, dict) else bool(data)
    ok = rover.toggle_autonomous(enabled)
    emit("autonomous_state", {"enabled": rover.auto.enabled, "accepted": ok},
         broadcast=True)


@socketio.on("ping_latency")
def on_ping(data):
    """Echo for client-side latency measurement."""
    emit("pong_latency", data)


# ---------------------------------------------------------------------------
# Entry point + graceful shutdown
# ---------------------------------------------------------------------------
def main():
    global rover
    rover = RoverController(socketio)
    rover.start()

    def handle_signal(signum, _frame):
        log.warning("Signal %s received -> graceful shutdown", signum)
        try:
            rover.shutdown()
        finally:
            os._exit(0)

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    log.info("Starting web server on %s:%d (async=%s, backend=%s, sim=%s)",
             config.WEB_HOST, config.WEB_PORT, _ASYNC_MODE,
             rover.gpio.backend_name, rover.gpio.simulated)
    try:
        socketio.run(app, host=config.WEB_HOST, port=config.WEB_PORT,
                     allow_unsafe_werkzeug=True)
    finally:
        rover.shutdown()


if __name__ == "__main__":
    main()
