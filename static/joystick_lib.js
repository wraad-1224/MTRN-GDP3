/* === static/joystick_lib.js  (v2) ===
 *
 * Two responsibilities:
 *   (A) A self-contained, highly-visible HTML5 <canvas> virtual joystick
 *       (no external library -> always renders). Large outer ring, 50px
 *       glowing knob, smooth tracking, mouse + touch, scroll-locked.
 *   (B) Full Socket.IO connection lifecycle: connecting / connected /
 *       disconnected, 1 Hz heartbeat ping->pong, latency + last-message age,
 *       auto-reconnect (10 tries @ 3 s) then manual Reconnect button.
 *
 * Drive mapping (tank / differential):
 *   forward = LEFT joystick  Y   (up = +, range -100..100)
 *   turn    = RIGHT joystick X   (right = +, range -100..100)
 * The backend turns (forward, turn) into left/right wheel speeds.
 */
(function () {
  "use strict";

  /* ============================ TUNING ============================ */
  var DEADZONE = 12;          // % (matches backend JOYSTICK_DEADZONE_PCT)
  var SEND_HZ = 20;           // joystick command rate
  var HEARTBEAT_MS = 1000;    // ping cadence
  var PONG_TIMEOUT_MS = 2000; // no pong within this -> "link dead"
  var MAX_RECONNECT = 10;     // auto-reconnect attempts
  var RECONNECT_DELAY = 3000; // ms between attempts
  var GREEN_CM = 50, YELLOW_CM = 30;          // distance colours
  // ----- gas/temp warning thresholds (mirror config.py) -----
  var MQ135_ALARM = 70, MQ5_ALARM = 60, TEMP_ALARM = 50;

  /* ====================================================================
   * (A) CUSTOM CANVAS JOYSTICK
   * ==================================================================== */
  function Joystick(canvas, opts) {
    opts = opts || {};
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.label = opts.label || "";
    this.onChange = opts.onChange || function () {};

    // Size: >=150px desktop, >=120px mobile. Knob = 50px diameter.
    var isMobile = Math.min(window.innerWidth, window.innerHeight) < 600;
    this.size = isMobile ? 150 : 190;           // canvas px (outer ring fits)
    this.outerR = this.size / 2 - 8;            // outer ring radius
    this.knobR = 25;                            // 50px knob
    this.maxR = this.outerR - this.knobR;       // knob travel limit

    // Device-pixel-ratio aware sizing for crisp circles.
    var dpr = window.devicePixelRatio || 1;
    canvas.style.width = this.size + "px";
    canvas.style.height = this.size + "px";
    canvas.width = this.size * dpr;
    canvas.height = this.size * dpr;
    this.ctx.scale(dpr, dpr);

    this.cx = this.size / 2;
    this.cy = this.size / 2;
    this.kx = this.cx;          // knob position
    this.ky = this.cy;
    this.active = false;
    this.x = 0;                 // normalized -100..100
    this.y = 0;

    this._bind();
    this.draw();
  }

  Joystick.prototype._bind = function () {
    var self = this;

    function pos(evt) {
      var rect = self.canvas.getBoundingClientRect();
      var p = (evt.touches && evt.touches[0]) || evt;
      return { x: p.clientX - rect.left, y: p.clientY - rect.top };
    }
    function start(evt) {
      evt.preventDefault();           // stop page scroll / text selection
      self.active = true;
      move(evt);
    }
    function move(evt) {
      if (!self.active) return;
      evt.preventDefault();
      var p = pos(evt);
      var dx = p.x - self.cx, dy = p.y - self.cy;
      var dist = Math.hypot(dx, dy);
      if (dist > self.maxR) {         // clamp knob inside the ring
        dx = dx / dist * self.maxR;
        dy = dy / dist * self.maxR;
      }
      self.kx = self.cx + dx;
      self.ky = self.cy + dy;
      // Normalize: x right-positive, y UP-positive (invert canvas y).
      self.x = clamp(Math.round((dx / self.maxR) * 100), -100, 100);
      self.y = clamp(Math.round((-dy / self.maxR) * 100), -100, 100);
      self.draw();
      self.onChange(self.x, self.y);
    }
    function end(evt) {
      if (!self.active) return;
      if (evt) evt.preventDefault();
      self.active = false;
      self.center();
    }

    // Mouse
    this.canvas.addEventListener("mousedown", start);
    window.addEventListener("mousemove", move);
    window.addEventListener("mouseup", end);
    // Touch (passive:false so preventDefault works -> no page scroll)
    this.canvas.addEventListener("touchstart", start, { passive: false });
    this.canvas.addEventListener("touchmove", move, { passive: false });
    this.canvas.addEventListener("touchend", end, { passive: false });
    this.canvas.addEventListener("touchcancel", end, { passive: false });
  };

  Joystick.prototype.center = function () {
    this.kx = this.cx;
    this.ky = this.cy;
    this.x = 0;
    this.y = 0;
    this.draw();
    this.onChange(0, 0);
  };

  Joystick.prototype.draw = function () {
    var ctx = this.ctx, s = this.size;
    var R = this.outerR;
    ctx.clearRect(0, 0, s, s);

    // ---- Outer base: a black "dished" round pad with a faint accent glow ----
    ctx.save();
    ctx.shadowColor = "rgba(0,173,181,0.45)";
    ctx.shadowBlur = 16;
    var base = ctx.createRadialGradient(
      this.cx, this.cy, R * 0.15, this.cx, this.cy, R);
    base.addColorStop(0, "#3a3a3a");   // raised center
    base.addColorStop(0.65, "#1b1b1b");
    base.addColorStop(1, "#000000");   // dark rim -> dish illusion
    ctx.beginPath();
    ctx.arc(this.cx, this.cy, R, 0, Math.PI * 2);
    ctx.fillStyle = base;
    ctx.fill();
    ctx.restore();

    // Bright outer rim so the round pad reads clearly on the dark panel.
    ctx.beginPath();
    ctx.arc(this.cx, this.cy, R, 0, Math.PI * 2);
    ctx.lineWidth = 3;
    ctx.strokeStyle = "rgba(255,255,255,0.30)";
    ctx.stroke();

    // Subtle inner travel ring + crosshair guides.
    ctx.beginPath();
    ctx.arc(this.cx, this.cy, this.maxR, 0, Math.PI * 2);
    ctx.lineWidth = 1;
    ctx.strokeStyle = "rgba(255,255,255,0.10)";
    ctx.stroke();
    ctx.strokeStyle = "rgba(255,255,255,0.10)";
    ctx.beginPath();
    ctx.moveTo(this.cx - R * 0.55, this.cy); ctx.lineTo(this.cx + R * 0.55, this.cy);
    ctx.moveTo(this.cx, this.cy - R * 0.55); ctx.lineTo(this.cx, this.cy + R * 0.55);
    ctx.stroke();

    // ---- Knob: glossy black sphere (real thumbstick look) ----
    ctx.save();
    ctx.shadowColor = "rgba(0,0,0,0.65)";   // drop shadow for depth
    ctx.shadowBlur = 12;
    ctx.shadowOffsetY = 5;
    var k = ctx.createRadialGradient(
      this.kx - this.knobR * 0.35, this.ky - this.knobR * 0.35, this.knobR * 0.1,
      this.kx, this.ky, this.knobR);
    k.addColorStop(0, "#5a5a5a");   // top-left lit
    k.addColorStop(0.55, "#202020");
    k.addColorStop(1, "#000000");   // pure black edge
    ctx.beginPath();
    ctx.arc(this.kx, this.ky, this.knobR, 0, Math.PI * 2);
    ctx.fillStyle = k;
    ctx.fill();
    ctx.restore();

    // Thin rim highlight around the knob.
    ctx.beginPath();
    ctx.arc(this.kx, this.ky, this.knobR, 0, Math.PI * 2);
    ctx.lineWidth = 2;
    ctx.strokeStyle = "rgba(255,255,255,0.35)";
    ctx.stroke();

    // Specular glossy highlight (top-left).
    ctx.beginPath();
    ctx.arc(this.kx - this.knobR * 0.32, this.ky - this.knobR * 0.32,
            this.knobR * 0.26, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(255,255,255,0.45)";
    ctx.fill();
  };

  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
  function applyDeadzone(v) { return Math.abs(v) < DEADZONE ? 0 : v; }

  /* ---- instantiate the two sticks ---- */
  var forward = 0, turn = 0;

  var leftJoy = new Joystick(document.getElementById("joyLeft"), {
    label: "FWD/BACK",
    onChange: function (x, y) {
      forward = applyDeadzone(y);
      document.getElementById("joyLeftY").textContent = Math.round(forward);
    }
  });
  var rightJoy = new Joystick(document.getElementById("joyRight"), {
    label: "TURN",
    onChange: function (x, y) {
      turn = applyDeadzone(x);
      document.getElementById("joyRightX").textContent = Math.round(turn);
    }
  });

  document.getElementById("btnResetJoy").addEventListener("click", function () {
    leftJoy.center();
    rightJoy.center();
  });

  /* ====================================================================
   * (B) SOCKET.IO CONNECTION LIFECYCLE
   * ==================================================================== */
  var autonomous = false;
  var reconnectCount = 0;
  var lastPingSent = 0;
  var lastPongTime = 0;
  var lastMsgTime = 0;
  var linkAlive = false;

  // Manual reconnection control so we can show the counter + manual button.
  // If Socket.IO isn't loaded (e.g. previewing the HTML with no server), fall
  // back to a no-op stub so the JOYSTICKS STILL RENDER AND MOVE -- only the
  // live telemetry is unavailable.
  var hasIO = (typeof io !== "undefined");
  var socket = hasIO ? io({
    reconnection: true,
    reconnectionAttempts: MAX_RECONNECT,
    reconnectionDelay: RECONNECT_DELAY,
    reconnectionDelayMax: RECONNECT_DELAY,
    timeout: 8000
  }) : {
    connected: false,
    on: function () {}, emit: function () {}, connect: function () {},
    io: { on: function () {} }
  };

  // ----- DOM refs -----
  var connDot = document.getElementById("connDot");
  var connText = document.getElementById("connText");
  var latencyEl = document.getElementById("latency");
  var lastMsgEl = document.getElementById("lastMsg");
  var reconnectEl = document.getElementById("reconnectCount");
  var btnReconnect = document.getElementById("btnReconnect");

  function setConnState(state) {
    // state: 'connecting' | 'connected' | 'disconnected'
    connDot.className = "dot " + (state === "connected" ? "connected"
                       : state === "connecting" ? "connecting" : "");
    connText.textContent = state.toUpperCase() + (state === "connecting" ? "…" : "");
    btnReconnect.disabled = (state === "connected");
  }
  if (hasIO) {
    setConnState("connecting");
  } else {
    setConnState("disconnected");
    connText.textContent = "OFFLINE (preview — no server)";
    btnReconnect.disabled = true;
  }

  function touchMsg() { lastMsgTime = Date.now(); }

  // ----- lifecycle events -----
  socket.on("connect", function () {
    reconnectCount = 0;
    reconnectEl.textContent = "#0";
    linkAlive = true;
    lastPongTime = Date.now();
    touchMsg();
    setConnState("connected");
  });

  socket.on("disconnect", function () {
    linkAlive = false;
    setConnState("disconnected");
    latencyEl.textContent = "-- ms";
  });

  socket.io.on("reconnect_attempt", function (n) {
    reconnectCount = n;
    reconnectEl.textContent = "#" + n;
    setConnState("connecting");
  });

  socket.io.on("reconnect_failed", function () {
    // Exhausted the 10 automatic attempts -> hand control to the user.
    setConnState("disconnected");
    flashBanner("warn", "Auto-reconnect failed — use the Reconnect button");
  });

  // Manual reconnect button.
  btnReconnect.addEventListener("click", function () {
    setConnState("connecting");
    reconnectCount = 0;
    reconnectEl.textContent = "#0";
    socket.connect();   // re-open if fully closed
  });

  // Server-pushed connection status (e.g. other clients joining/leaving).
  socket.on("connection_status", function (d) { touchMsg(); });

  /* ----- Heartbeat: ping every 1 s, expect pong ----- */
  setInterval(function () {
    if (!socket.connected) return;
    lastPingSent = Date.now();
    socket.emit("ping", { t: lastPingSent });
  }, HEARTBEAT_MS);

  socket.on("pong", function () {
    lastPongTime = Date.now();
    linkAlive = true;
    touchMsg();
    latencyEl.textContent = (Date.now() - lastPingSent) + " ms";
  });

  /* ----- 2 Hz UI ticker: last-message age + dead-link detection ----- */
  setInterval(function () {
    // "Last message: X.Xs ago"
    if (lastMsgTime) {
      lastMsgEl.textContent = ((Date.now() - lastMsgTime) / 1000).toFixed(1) + " s ago";
    }
    // If connected but no pong within timeout -> treat the link as dead.
    if (socket.connected && (Date.now() - lastPongTime) > PONG_TIMEOUT_MS) {
      if (linkAlive) {
        linkAlive = false;
        setConnState("disconnected");
        connText.textContent = "DISCONNECTED (no heartbeat)";
        latencyEl.textContent = "-- ms";
      }
    }
  }, 500);

  /* ====================================================================
   * COMMAND STREAM (20 Hz). Always emit while connected & manual so the
   * backend motion watchdog stays fed and a centered stick -> 0,0 stop.
   * ==================================================================== */
  setInterval(function () {
    if (!socket.connected || autonomous) return;
    socket.emit("joystick", { forward: Math.round(forward), turn: Math.round(turn) });
  }, 1000 / SEND_HZ);

  /* ====================================================================
   * COMMAND BUTTONS
   * ==================================================================== */
  document.getElementById("btnEstop").addEventListener("click", function () {
    if (confirm("Trigger EMERGENCY STOP? All motors will halt immediately.")) {
      socket.emit("emergency_stop", {});
      flashBanner("critical", "EMERGENCY STOP SENT");
    }
  });
  document.getElementById("btnResetEstop").addEventListener("click", function () {
    socket.emit("reset_emergency", {});
  });
  document.getElementById("btnFirstaid").addEventListener("click", function () {
    if (confirm("Release first-aid compartment?")) {
      socket.emit("release_firstaid", {});
    }
  });
  var autoToggle = document.getElementById("autoToggle");
  autoToggle.addEventListener("change", function () {
    socket.emit("autonomous_toggle", { enabled: autoToggle.checked });
  });
  socket.on("autonomous_state", function (d) {
    touchMsg();
    autonomous = !!d.enabled;
    autoToggle.checked = autonomous;
    if (autonomous) { leftJoy.center(); rightJoy.center(); }
  });

  /* ====================================================================
   * WARNING BANNER + ALERTS
   * ==================================================================== */
  var banner = document.getElementById("banner");
  var bannerTimer = null;
  function flashBanner(level, msg) {
    banner.className = "show " + level;
    banner.textContent = msg;
    if (bannerTimer) clearTimeout(bannerTimer);
    bannerTimer = setTimeout(function () { banner.className = ""; }, 5000);
  }
  socket.on("alert", function (d) {
    touchMsg();
    flashBanner(d.level || "info", d.msg || "");
  });

  /* ====================================================================
   * TELEMETRY RENDERING
   * ==================================================================== */
  socket.on("motor_status", function (d) {
    touchMsg();
    document.getElementById("leftSpeed").textContent = Math.round(d.left);
    document.getElementById("rightSpeed").textContent = Math.round(d.right);
    var a = d.autonomous || {};
    var action = a.enabled ? ("AUTO: " + (a.last_action || "")) : "manual";
    if (d.emergency) action = "⛔ E-STOP LATCHED";
    else if (d.motors_disabled) action = "🔥 MOTORS DISABLED (thermal)";
    document.getElementById("autoAction").textContent = action;
  });

  socket.on("system_status", function (d) {
    touchMsg();
    document.getElementById("cpuTemp").textContent =
      (d.cpu_temp_c == null ? "n/a" : d.cpu_temp_c + " °C");
    document.getElementById("uptime").textContent = d.uptime_str || "--";
    document.getElementById("lastCmd").textContent =
      d.last_command + " (" + d.last_command_age_s + "s)";
    var be = d.backend + (d.simulated ? " (SIM)" : "");
    document.getElementById("backend").textContent = be;
    document.getElementById("footerBackend").textContent = "backend: " + be;
  });

  socket.on("sensor_update", function (d) {
    touchMsg();
    setGauge("g_mq135", d.mq135_pct, 100, d.mq135_pct + "%", d.alarms.mq135);
    setGauge("g_mq5", d.mq5_pct, 100, d.mq5_pct + "%", d.alarms.mq5);
    setGauge("g_temp", d.temperature_c, 80, d.temperature_c + " °C", d.alarms.temp);
    setGauge("g_batt", d.battery_pct, 100, Math.round(d.battery_pct) + "%",
             d.battery_pct < 15);
    document.getElementById("battV").textContent = d.battery_v.toFixed(1) + " V";

    for (var k in d.distances) {
      if (d.distances.hasOwnProperty(k)) setDistance(k, d.distances[k]);
    }

    // Persistent red banner while gas/temp thresholds are exceeded.
    if (d.alarms.mq5 || d.alarms.mq135) {
      flashBanner("critical", "⚠ GAS THRESHOLD EXCEEDED — speed limited");
    } else if (d.alarms.temp) {
      flashBanner("warn", "⚠ HIGH TEMPERATURE");
    }
  });

  function setGauge(id, value, max, label, alarm) {
    var el = document.getElementById(id);
    if (!el) return;
    var pct = clamp((value / max) * 100, 0, 100);
    el.querySelector(".bar > span").style.width = pct + "%";
    el.querySelector(".val").textContent = label;
    el.classList.toggle("alarm", !!alarm);
  }

  function setDistance(key, cm) {
    var row = document.querySelector('.dist-row[data-k="' + key + '"]');
    if (!row) return;
    var span = row.querySelector(".bar > span");
    var pct = clamp((cm / 200) * 100, 0, 100);   // scale 0..200 cm
    var color = cm < YELLOW_CM ? "var(--red)"
              : (cm < GREEN_CM ? "var(--yellow)" : "var(--green)");
    span.style.width = pct + "%";
    span.style.background = color;
    row.querySelector(".cm").textContent = Math.round(cm) + " cm";
  }

  // Re-center sticks if the window is resized (canvas geometry changes).
  window.addEventListener("resize", function () {
    leftJoy.center();
    rightJoy.center();
  });
})();
