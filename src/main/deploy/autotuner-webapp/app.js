// Autotuner wizard UI. Drives the human through PROCESS.md step by step.
//
// Design rules:
// - Automate everything the robot bridge can determine or do itself - factory reset, current
//   limits, feedback config, soft limits, follower alignment, kS/kG, kV/kA, kP are all
//   measured/decided automatically. A human only ever does two kinds of things here: physically
//   move the mechanism by hand (nothing else can prove a gear ratio or a direction convention),
//   or make a genuine design choice (cruise velocity, a mechanism's key).
// - Every field the human types is mirrored into `state.reg` immediately, and every step's body()
//   reads its defaults from there - so switching steps (or coming back later) never loses what was
//   typed in, even though the DOM gets rebuilt on navigation.
// - One focused action at a time: the main panel shows only the current step; telemetry lives in a
//   small side panel, just enough to see what's happening, not the point of the page.

const state = {
  nt: null,
  mechKey: "",
  gearRatio: 1,
  voltLimit: 5,
  gains: { kP: 0, kI: 0, kD: 0, kS: 0, kV: 0, kA: 0, kG: 0 },
  mm: { cruiseVelocity: 0, acceleration: 0 },
  nextRequestId: 1,
  pendingRequestId: null,
  pendingCallback: null,
  // Global (not per-mechanism) - published by the robot as soon as it's connected, before any
  // mechanism is registered, so Step 0 can ask for a sim-only moment of inertia.
  globalSimulated: false,
  // Global (not per-mechanism) - the robot's own ground truth for whether it's actually enabled
  // in Teleop right now. Read directly instead of asking the human to self-report it with a
  // checkbox - see waitForEnabledThen().
  robotEnabled: false,
  // setInterval id for whatever waitForEnabledThen() call is currently waiting on the robot to
  // go enabled - cleared whenever a new one starts or the step changes, so switching steps never
  // leaves a stale poll quietly firing an action on the wrong step later.
  enableWaitInterval: null,
  telemetry: {
    pos: null, vel: null, accel: null, volts: null, current: null, raw: null,
    registered: false, connected: false, simulated: false, setupError: "",
    knownInCode: false, knownAsName: "",
    configuredGearRatio: null, followers: [],
    softLimitFwd: null, softLimitRev: null, softLimitFwdEn: null, softLimitRevEn: null,
  },
  history: [],
  plotZoom: null, // {startT, endT} time window, or null for the full history - see drawPlot()
  plotDrag: null, // {startPx, curPx} while a drag-to-zoom is in progress
  plotSeries: { pos: true, vel: false, volts: true }, // which series are checked on in the graph
  // Follower CAN IDs queued to ride along on the NEXT handMoveCheck (Step 1) - cleared once that
  // move is actually sent, since the backend has committed them by then either way.
  pendingFollowerIds: [],
  stepIndex: 0,
  stepStatus: {}, // index -> 'done' | 'failed'
  highestUnlocked: 0,
  // Everything the human has typed, keyed by field name - persists across step navigation.
  reg: { key: "", canBus: "rio", canId: "", gravityType: "none", momentOfInertia: "", gearRatio: "", expectedUnits: "1", followerCanId: "", cancoderId: "", neutralMode: "", mmCruise: "", mmAccel: "", kpTarget: "0.5", simPosition: "0" },
};

const topic = (name) => `/Autotuner/${state.mechKey}/${name}`;

function bindPersisted(id, field, isCheckbox) {
  const el = document.getElementById(id);
  if (!el) return;
  if (isCheckbox) el.checked = !!state.reg[field];
  else el.value = state.reg[field] ?? "";
  el.oninput = () => {
    state.reg[field] = isCheckbox ? el.checked : el.value;
  };
}

// ---------------- NT wiring ----------------

// The dashboard is always served from the same host as the NT4 server it needs to talk to -
// either AutotunerWebServer on the robot itself, or the standalone test server pointed at this
// same sim/robot - so there's never actually a different address to type in. `location.hostname`
// is empty when the page is opened as a bare file (no server at all); "localhost" is the only
// sane fallback there.
function ntHostAndPort() {
  return `${location.hostname || "localhost"}:5810`;
}

function connect() {
  if (state.nt) state.nt.disconnect();
  state.nt = new NT4.Client("Autotuner", () => {}, onValue, onConnected, onDisconnected);
  state.nt.connect(ntHostAndPort());
}

function onConnected() {
  setConnStatus(true);
  state.nt.subscribe(["/Autotuner"], { prefix: true });
  if (state.mechKey) republish();
}

function onDisconnected() {
  setConnStatus(false);
  // Auto-retry - there's no manual Connect button any more, so losing the connection (sim/robot
  // restarting, a USB/network blip) has to recover on its own instead of leaving the page stuck.
  setTimeout(connect, 2000);
}

function republish() {
  if (!state.nt || !state.nt.isConnected || !state.mechKey) return;
  state.nt.publishTopic(topic("setupRequest"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("controlMode"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("voltageCommandVolts"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("targetPositionRotations"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("gains"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("motionMagicConfig"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("voltLimit"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("runTestRequest"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("estop"), NT4.TYPE.BOOLEAN);
}

function onValue(name, value) {
  if (name === "/Autotuner/isSimulation") {
    const next = !!value;
    if (next !== state.globalSimulated) {
      state.globalSimulated = next;
      // Only Step 0's MOI field visibility depends on this, and the robot republishes every
      // tick - re-render only on an actual change, not every single tick.
      if (state.stepIndex === 0) renderStepBody();
    }
    return;
  }
  if (name === "/Autotuner/robotEnabled") {
    state.robotEnabled = !!value;
    return;
  }
  const prefix = `/Autotuner/${state.mechKey}/`;
  if (!state.mechKey || !name.startsWith(prefix)) return;
  const field = name.slice(prefix.length);
  const t = state.telemetry;
  switch (field) {
    case "positionRotations": t.pos = value; break;
    case "velocityRotPerSec": t.vel = value; break;
    case "accelRotPerSecSq": t.accel = value; break;
    case "appliedVolts": t.volts = value; break;
    case "supplyCurrentAmps": t.current = value; break;
    case "rawSensorRotations": t.raw = value; break;
    case "registered": t.registered = !!value; break;
    case "connected": t.connected = !!value; break;
    case "simulated": t.simulated = !!value; break;
    case "setupError": t.setupError = value; break;
    case "knownInCode": t.knownInCode = !!value; break;
    case "knownAsName": t.knownAsName = value; break;
    case "configuredGearRatio": t.configuredGearRatio = value; break;
    case "followers":
      try { t.followers = JSON.parse(value); } catch { t.followers = []; }
      renderFollowerTiles();
      break;
    case "softLimitForwardRotations": t.softLimitFwd = value; break;
    case "softLimitReverseRotations": t.softLimitRev = value; break;
    case "softLimitForwardEnabled": t.softLimitFwdEn = !!value; break;
    case "softLimitReverseEnabled": t.softLimitRevEn = !!value; break;
    case "lastTestResult": handleTestResult(value); break;
  }
  renderTelemetry();
  if (field === "velocityRotPerSec" || field === "positionRotations") {
    state.history.push({ t: performance.now(), pos: t.pos, vel: t.vel, volts: t.volts });
    if (state.history.length > 300) state.history.shift();
    drawPlot();
  }
}

function setConnStatus(connected) {
  const el = document.getElementById("connStatus");
  el.textContent = connected ? "connected" : "disconnected";
  el.className = "status " + (connected ? "connected" : "disconnected");
}

function setControlMode(mode) {
  state.nt?.setValue(topic("controlMode"), mode);
}

function sendGains() {
  state.nt?.setValue(topic("gains"), JSON.stringify(state.gains));
}

function sendMotionMagicConfig() {
  state.nt?.setValue(topic("motionMagicConfig"), JSON.stringify(state.mm));
}

/**
 * Runs one scripted test on the robot and calls onResult with the parsed JSON result - possibly
 * more than once: a hand-move-based test (handMoveCheck, setZeroOffset, markLimit, on real
 * hardware) first calls back with `pending: true` and instructions, then calls back again with
 * the real pass/fail once the human has actually disabled, moved the mechanism, and re-enabled.
 * handMoveCheck's result also carries any queued followers' alignment, determined from that
 * same move - see Step 1.
 */
function runTest(kind, params, onResult) {
  const requestId = state.nextRequestId++;
  state.pendingRequestId = requestId;
  state.pendingCallback = onResult;
  state.nt?.setValue(topic("runTestRequest"), JSON.stringify({ requestId, kind, ...params }));
}

/**
 * For the handful of actions that genuinely need the robot enabled to do anything (registering a
 * mechanism, and the voltage-driven searches) - shows an inline reminder in that step's own
 * question area and waits on the robot's own `robotEnabled` telemetry instead of asking the human
 * to self-report it with a checkbox. Runs `action()` immediately if already enabled; otherwise
 * polls until it is, then runs it automatically - no further click needed.
 */
function waitForEnabledThen(resultEl, action) {
  if (state.enableWaitInterval) {
    clearInterval(state.enableWaitInterval);
    state.enableWaitInterval = null;
  }
  if (state.robotEnabled) {
    action();
    return;
  }
  resultEl.innerHTML = `<div class="enableNotice">Enable the robot now in <b>Teleop</b> — say "Enabling" out loud, wait for someone else to call back "Clear", then flip it to enabled. This continues automatically once it is.</div>`;
  state.enableWaitInterval = setInterval(() => {
    if (!state.robotEnabled) return;
    clearInterval(state.enableWaitInterval);
    state.enableWaitInterval = null;
    action();
  }, 250);
}

function handleTestResult(jsonStr) {
  let result;
  try {
    result = JSON.parse(jsonStr);
  } catch {
    return;
  }
  if (result.requestId !== state.pendingRequestId) return;
  state.pendingCallback?.(result);
}

// ---------------- Telemetry display ----------------

function renderTelemetry() {
  const t = state.telemetry;
  const fmt = (v) => (v === null || v === undefined ? "—" : Number(v).toFixed(3));
  document.getElementById("tPos").textContent = fmt(t.pos);
  document.getElementById("tVel").textContent = fmt(t.vel);
  document.getElementById("tAccel").textContent = fmt(t.accel);
  document.getElementById("tVolts").textContent = fmt(t.volts);
  document.getElementById("tCurrent").textContent = fmt(t.current);
  document.getElementById("tRaw").textContent = fmt(t.raw);
  document.getElementById("registeredHint").style.display = t.registered ? "none" : "block";
  const errHint = document.getElementById("setupErrorHint");
  errHint.hidden = !t.setupError;
  errHint.textContent = t.setupError ? "Setup error: " + t.setupError : "";
  document.getElementById("simBadge").hidden = !t.simulated;
  document.getElementById("simPositionBox").hidden = !t.simulated;
  renderConfigSummary();
}

// Shows every value chosen or measured so far, across all steps - a running record of the
// tuning session, since the main panel only ever shows one step at a time.
function renderConfigSummary() {
  const body = document.getElementById("configSummaryBody");
  if (!body) return;
  const r = state.reg;
  const g = state.gains;
  const t = state.telemetry;
  const rows = [
    ["Key", r.key || "—"],
    ["CAN", r.canId !== "" ? `${r.canId} (${r.canBus || "rio"})` : "—"],
    ["Gravity type", r.gravityType],
    ["Gear ratio", state.stepStatus[1] ? state.gearRatio : "—"],
    ["Followers", t.followers.length ? t.followers.map((f) => `#${f.canId} ${f.aligned ? "aligned" : "opposed"}`).join(", ") : "none"],
    ["Zero set", state.stepStatus[3] ? "yes" : "—"],
    ["Fwd limit", t.softLimitFwdEn ? Number(t.softLimitFwd).toFixed(3) : "none"],
    ["Rev limit", t.softLimitRevEn ? Number(t.softLimitRev).toFixed(3) : "none"],
    ["Neutral mode", r.neutralMode || "—"],
    ["kS/kG", state.stepStatus[6] ? `${g.kS || g.kG}` : "—"],
    ["kV/kA", state.stepStatus[7] ? `${g.kV} / ${g.kA}` : "—"],
    ["Cruise/accel", state.stepStatus[8] ? `${r.mmCruise} / ${r.mmAccel}` : "—"],
    ["kP", state.stepStatus[9] ? g.kP : "—"],
  ];
  body.innerHTML = rows.map(([label, value]) => `<div class="summaryRow"><span>${label}</span><b>${value}</b></div>`).join("");
}

// Only rendered on Step 1's own body (not a persistent sidebar fixture) - the element only
// exists while that step is mounted, so this no-ops harmlessly on every other step.
function renderFollowerTiles() {
  const box = document.getElementById("followerTilesInline");
  if (!box) return;
  box.innerHTML = state.telemetry.followers
    .map((f) => `<span class="tile ${f.aligned ? "aligned" : "opposed"}">#${f.canId} ${f.aligned ? "aligned" : "opposed"}</span>`)
    .join("");
}

// Position, velocity, and applied volts are all independently toggleable (see the checkboxes in
// the graph legend) rather than the dashboard guessing which one is "relevant" per step - a human
// tuning by hand may well want to see more than one at once.
const PLOT_SERIES = {
  pos: { key: "pos", color: "#e8384f", label: "Position (rot)" },
  vel: { key: "vel", color: "#3b82f6", label: "Velocity (rot/s)" },
  volts: { key: "volts", color: "#3ecf7a", label: "Applied volts (V)" },
};

function updateGraphHeader() {
  const title = document.getElementById("graphTitle");
  if (title) title.textContent = "Telemetry over time";
}

/**
 * The one canonical definition of "what time window is currently shown" - everything else
 * (rendering, pixel<->time mapping for drag/scroll) must derive from this SAME window, not
 * independently re-derive it from whatever happens to be visible. Mixing those two was the
 * actual zoom bug: the rendered x-axis was spaced by array INDEX while the zoom math worked in
 * TIME, and the "current window" used by zoom math came from the sparse visible points' own
 * extent rather than the stored zoom boundaries - two different, drifting ideas of "now" that
 * silently fought each other and made any drag/scroll snap back toward the full view.
 */
function currentPlotWindow() {
  if (state.plotZoom) return [state.plotZoom.startT, state.plotZoom.endT];
  if (state.history.length === 0) return [0, 1];
  return [state.history[0].t, state.history[state.history.length - 1].t];
}

const PLOT_LEFT_MARGIN = 46;

function drawPlot() {
  const canvas = document.getElementById("plot");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  document.getElementById("graphResetZoom").hidden = !state.plotZoom;

  const [t0, t1] = currentPlotWindow();
  const timeRange = t1 - t0 || 1;
  const visible = state.history.filter((h) => h.t >= t0 && h.t <= t1);
  if (visible.length < 2) return;
  const plotWidth = canvas.width - PLOT_LEFT_MARGIN;

  let labelRow = 0;
  for (const seriesKey of Object.keys(PLOT_SERIES)) {
    if (!state.plotSeries[seriesKey]) continue;
    const { key, color, label } = PLOT_SERIES[seriesKey];
    const values = visible.map((h) => h[key]).filter((v) => v !== null && v !== undefined);
    if (values.length < 2) continue;
    // Auto-fits to whatever is currently visible (zoomed or not), not the whole history, so the
    // height always matches the data actually on screen.
    const min = Math.min(...values);
    const max = Math.max(...values);
    const range = max - min || 1;

    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    let started = false;
    for (const h of visible) {
      const v = h[key];
      if (v === null || v === undefined) continue;
      const x = PLOT_LEFT_MARGIN + ((h.t - t0) / timeRange) * plotWidth;
      const y = canvas.height - ((v - min) / range) * canvas.height;
      if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
    }
    ctx.stroke();

    // Each visible series gets its own min/max in its own color, stacked in the left margin -
    // their scales are independent (rotations, rot/s, volts), so one shared axis would be
    // meaningless whenever more than one is checked at once.
    ctx.fillStyle = color;
    ctx.font = "10px sans-serif";
    ctx.textAlign = "right";
    const rowY = 11 + labelRow * 12;
    ctx.fillText(`${label}: ${min.toFixed(2)}–${max.toFixed(2)}`, canvas.width - 6, rowY);
    labelRow++;
  }

  if (labelRow > 0) {
    ctx.strokeStyle = "#392f3a";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(PLOT_LEFT_MARGIN, 0);
    ctx.lineTo(PLOT_LEFT_MARGIN, canvas.height);
    ctx.stroke();
  }

  // Drag-to-zoom selection overlay, drawn last so it sits on top of the data.
  if (state.plotDrag) {
    const { startPx, curPx } = state.plotDrag;
    const x0 = Math.min(startPx, curPx);
    const w = Math.abs(curPx - startPx);
    ctx.fillStyle = "rgba(232,56,79,0.15)";
    ctx.fillRect(x0, 0, w, canvas.height);
    ctx.strokeStyle = "rgba(232,56,79,0.6)";
    ctx.strokeRect(x0, 0, w, canvas.height);
  }
}

function plotPixelToClientX(canvas, clientX) {
  const rect = canvas.getBoundingClientRect();
  const scaleX = canvas.width / rect.width;
  return (clientX - rect.left) * scaleX;
}

function plotPxToTime(px, canvas, t0, t1) {
  const frac = Math.min(1, Math.max(0, (px - PLOT_LEFT_MARGIN) / (canvas.width - PLOT_LEFT_MARGIN)));
  return t0 + frac * (t1 - t0 || 1);
}

function wirePlotInteraction() {
  const canvas = document.getElementById("plot");
  if (!canvas) return;

  canvas.onmousedown = (e) => {
    const px = plotPixelToClientX(canvas, e.clientX);
    if (px < PLOT_LEFT_MARGIN) return;
    state.plotDrag = { startPx: px, curPx: px };
  };
  canvas.onmousemove = (e) => {
    if (!state.plotDrag) return;
    state.plotDrag.curPx = plotPixelToClientX(canvas, e.clientX);
    drawPlot();
  };
  window.addEventListener("mouseup", () => {
    if (!state.plotDrag) return;
    const { startPx, curPx } = state.plotDrag;
    state.plotDrag = null;
    if (Math.abs(curPx - startPx) < 5) {
      drawPlot();
      return; // too small to be an intentional drag - treat as a stray click, not a zoom
    }
    const [t0, t1] = currentPlotWindow();
    const za = plotPxToTime(Math.min(startPx, curPx), canvas, t0, t1);
    const zb = plotPxToTime(Math.max(startPx, curPx), canvas, t0, t1);
    state.plotZoom = { startT: za, endT: zb };
    drawPlot();
  });
  canvas.onwheel = (e) => {
    e.preventDefault();
    if (state.history.length < 2) return;
    const [t0, t1] = currentPlotWindow();
    const px = plotPixelToClientX(canvas, e.clientX);
    const cursorT = plotPxToTime(px, canvas, t0, t1);
    const range = t1 - t0 || 1;
    const factor = e.deltaY > 0 ? 1.25 : 0.8;
    let newRange = range * factor;
    const [fullT0, fullT1] = [state.history[0].t, state.history[state.history.length - 1].t];
    const fullRange = fullT1 - fullT0 || 1;
    if (newRange >= fullRange) {
      state.plotZoom = null;
      drawPlot();
      return;
    }
    newRange = Math.max(newRange, 200); // don't zoom in past ~200ms, there's nothing useful below that
    const cursorFrac = (cursorT - t0) / range;
    const newT0 = cursorT - cursorFrac * newRange;
    state.plotZoom = { startT: newT0, endT: newT0 + newRange };
    drawPlot();
  };
  canvas.ondblclick = () => {
    state.plotZoom = null;
    drawPlot();
  };
  document.getElementById("graphResetZoom").onclick = () => {
    state.plotZoom = null;
    drawPlot();
  };
  for (const seriesKey of Object.keys(PLOT_SERIES)) {
    const box = document.getElementById(`plotToggle_${seriesKey}`);
    if (!box) continue;
    box.checked = state.plotSeries[seriesKey];
    box.onchange = (e) => {
      state.plotSeries[seriesKey] = e.target.checked;
      drawPlot();
    };
  }
}

// ---------------- Steps ----------------

function checkResultHtml(pass, message) {
  return `<div class="checkResult ${pass ? "pass" : "fail"}">${pass ? "✓ PASS" : "✗ FAIL"} — ${message}</div>`;
}

function running(container, text) {
  container.innerHTML = `<p class="hint"><span class="spinner"></span>${text}</p>`;
}

const STEPS = [
  {
    title: "0. Register mechanism",
    body: () => `
      <h2>Register the leader motor</h2>
      <p class="prompt">Enter the CAN ID found on Phoenix Tuner.</p>
      <label>Mechanism key (just a name for this session)<input type="text" id="s0_key" placeholder="e.g. IntakePivot" /></label>
      <div class="row">
        <label>CAN bus<input type="text" id="s0_bus" /></label>
        <label>Leader motor CAN ID<input type="number" id="s0_canId" /></label>
      </div>
      <label>Gravity type
        <select id="s0_gravity">
          <option value="none">None (roller / horizontal)</option>
          <option value="Arm_Cosine">Arm_Cosine (pivot)</option>
          <option value="Elevator_Static">Elevator_Static (elevator)</option>
        </select>
      </label>
      ${state.globalSimulated ? `
      <label>Moment of inertia, kg·m² (sim only — leave blank for a generic placeholder; elevators use a separate built-in mass estimate instead, since MOI isn't the right unit for those)
        <input type="number" step="any" id="s0_moi" placeholder="e.g. 0.05" />
      </label>` : ""}
      <button class="big" id="s0_register">Register mechanism</button>
      <div id="s0_result"></div>`,
    wire: () => {
      bindPersisted("s0_key", "key");
      bindPersisted("s0_bus", "canBus");
      bindPersisted("s0_canId", "canId");
      document.getElementById("s0_gravity").value = state.reg.gravityType;
      document.getElementById("s0_gravity").onchange = (e) => (state.reg.gravityType = e.target.value);
      if (state.globalSimulated) bindPersisted("s0_moi", "momentOfInertia");

      document.getElementById("s0_register").onclick = () => {
        const key = state.reg.key.trim();
        const resultEl = document.getElementById("s0_result");
        if (!key || state.reg.canId === "") {
          resultEl.innerHTML = checkResultHtml(false, "Give this mechanism a key and a CAN ID first.");
          return;
        }
        state.mechKey = key;
        republish();
        const setup = {
          canId: Number(state.reg.canId),
          canBus: state.reg.canBus.trim() || "rio",
          gravityType: state.reg.gravityType,
        };
        if (state.globalSimulated && state.reg.momentOfInertia !== "") {
          setup.momentOfInertia = Number(state.reg.momentOfInertia);
        }
        running(resultEl, "Connecting…");
        setTimeout(() => state.nt?.setValue(topic("setupRequest"), JSON.stringify(setup)), 150);
        pollForRegistration(resultEl);
      };
    },
  },
  {
    title: "1. Gear ratio, direction & followers",
    body: () => `
      <h2>Move it by hand</h2>
      <p class="prompt">Pick a distance, and optionally queue any follower motors' CAN IDs - their alignment gets determined from this SAME move, no need to repeat it per follower. Then click below to grab the current position as the starting point. On real hardware you'll be told to disable the robot, move the mechanism, then re-enable; the final position is grabbed the instant you do. (In sim, use the "Sim position" box in the sidebar instead of your hands.)</p>
      <div class="row">
        <label>Gear ratio (motor rotations per 1 mechanism rotation)<input type="number" step="any" id="s1_ratio" /></label>
        <label>Distance you're about to move it, in mechanism units<input type="number" step="any" id="s1_x" /></label>
      </div>
      <div class="row">
        <label>Follower CAN ID (optional)<input type="number" id="s1_followerId" /></label>
        <button id="s1_queueFollower">Queue for this move</button>
      </div>
      <div id="s1_queuedFollowers" class="tileBox"></div>
      <button class="big" id="s1_run">Grab starting position</button>
      <div id="s1_result"></div>
      <div id="followerTilesInline" class="tileBox"></div>`,
    wire: () => {
      bindPersisted("s1_ratio", "gearRatio");
      bindPersisted("s1_x", "expectedUnits");
      bindPersisted("s1_followerId", "followerCanId");
      renderFollowerTiles();

      const renderQueued = () => {
        document.getElementById("s1_queuedFollowers").innerHTML = state.pendingFollowerIds
          .map((id, i) => `<span class="tile">#${id} <a data-i="${i}" class="tileRemove">×</a></span>`)
          .join("");
        document.querySelectorAll("#s1_queuedFollowers .tileRemove").forEach((el) => {
          el.onclick = () => {
            state.pendingFollowerIds.splice(Number(el.dataset.i), 1);
            renderQueued();
          };
        });
      };
      renderQueued();

      document.getElementById("s1_queueFollower").onclick = () => {
        const id = Number(state.reg.followerCanId);
        if (!id) return;
        state.pendingFollowerIds.push(id);
        state.reg.followerCanId = "";
        document.getElementById("s1_followerId").value = "";
        renderQueued();
      };

      document.getElementById("s1_run").onclick = () => {
        const gearRatio = Number(state.reg.gearRatio);
        const expectedUnits = Number(state.reg.expectedUnits);
        const resultEl = document.getElementById("s1_result");
        if (!Number.isFinite(gearRatio) || gearRatio <= 0) {
          resultEl.innerHTML = checkResultHtml(false, "Enter a gear ratio greater than 0 first.");
          return;
        }
        if (!Number.isFinite(expectedUnits) || expectedUnits === 0) {
          resultEl.innerHTML = checkResultHtml(false, "Enter a non-zero distance you're about to move it first.");
          return;
        }
        const followerCanIds = state.pendingFollowerIds.slice();
        running(resultEl, "Grabbing starting position…");
        runTest("handMoveCheck", { gearRatio, expectedUnits, followerCanIds }, (result) => {
          if (result.pending) {
            resultEl.innerHTML = `<p class="hint">${result.message}</p>`;
            return;
          }
          state.gearRatio = gearRatio;
          state.pendingFollowerIds = [];
          renderQueued();
          setStepResult(1, result.pass);
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
        });
      };
    },
  },
  {
    title: "2. CANcoder",
    body: () => `
      <h2>Add a CANcoder?</h2>
      <p class="prompt">If this mechanism has a CANcoder (assumed mounted 1:1 on the mechanism), add it. Otherwise skip.</p>
      <div class="row">
        <label>CANcoder CAN ID<input type="number" id="s3_id" /></label>
        <button id="s3_add">Add CANcoder</button>
      </div>
      <div id="s3_result"></div>
      <button class="secondary" id="s3_skip">No CANcoder — continue</button>`,
    wire: () => {
      bindPersisted("s3_id", "cancoderId");
      document.getElementById("s3_add").onclick = () => {
        const cancoderId = Number(state.reg.cancoderId);
        if (!cancoderId) return;
        const resultEl = document.getElementById("s3_result");
        running(resultEl, "Adding…");
        runTest("addCancoder", { cancoderId }, (result) => {
          setStepResult(2, result.pass);
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
        });
      };
      document.getElementById("s3_skip").onclick = () => setStepResult(2, true);
    },
  },
  {
    title: "3. Set zero",
    body: () => `
      <h2>Hold at true zero</h2>
      <p class="prompt">Click below, then follow the on-screen instructions — on real hardware you'll be told to disable the robot, hold the mechanism at its true zero, then re-enable. This makes "here" read as 0. Do this before marking soft limits, since limit positions are meaningless without a correct zero first.</p>
      <button class="big" id="s4_run">Start</button>
      <div id="s4_result"></div>`,
    wire: () => {
      document.getElementById("s4_run").onclick = () => {
        const resultEl = document.getElementById("s4_result");
        running(resultEl, "Starting…");
        runTest("setZeroOffset", {}, (result) => {
          if (result.pending) {
            resultEl.innerHTML = `<p class="hint">${result.message}</p>`;
            return;
          }
          setStepResult(3, result.pass);
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
        });
      };
    },
  },
  {
    title: "4. Soft limits",
    body: () => `
      <h2>Mark the travel extremes</h2>
      <p class="prompt">Rollers and continuously-spinning mechanisms have no travel limits — skip this step for those. Otherwise: click a button below, then follow the on-screen instructions — on real hardware you'll be told to disable, hold the mechanism at that extreme, then re-enable. No voltage applied — the dashboard just records where you're holding it, with a safety margin. Mark forward and reverse as two separate disable/move/enable cycles.</p>
      <div class="row">
        <div>
          <button id="s5_forward">Mark forward limit (holding here)</button>
          <button class="secondary" id="s5_clearForward" hidden>Clear forward limit</button>
          <p class="hint" id="s5_fwdStatus"></p>
        </div>
        <div>
          <button id="s5_reverse">Mark reverse limit (holding here)</button>
          <button class="secondary" id="s5_clearReverse" hidden>Clear reverse limit</button>
          <p class="hint" id="s5_revStatus"></p>
        </div>
      </div>
      <div id="s5_result"></div>
      <button class="secondary" id="s5_skip">Skip — this is a roller</button>`,
    wire: () => {
      const refreshStatus = () => {
        const t = state.telemetry;
        document.getElementById("s5_fwdStatus").textContent = t.softLimitFwdEn
          ? `Forward limit set at ${Number(t.softLimitFwd).toFixed(3)} rotations.`
          : "No forward limit set.";
        document.getElementById("s5_clearForward").hidden = !t.softLimitFwdEn;
        document.getElementById("s5_revStatus").textContent = t.softLimitRevEn
          ? `Reverse limit set at ${Number(t.softLimitRev).toFixed(3)} rotations.`
          : "No reverse limit set.";
        document.getElementById("s5_clearReverse").hidden = !t.softLimitRevEn;
      };
      const mark = (which) => {
        const resultEl = document.getElementById("s5_result");
        running(resultEl, "Starting…");
        runTest("markLimit", { which }, (result) => {
          if (result.pending) {
            resultEl.innerHTML = `<p class="hint">${result.message}</p>`;
            return;
          }
          setStepResult(4, result.pass);
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
          refreshStatus();
        });
      };
      const clear = (which) => {
        const resultEl = document.getElementById("s5_result");
        running(resultEl, "Clearing…");
        runTest("clearLimit", { which }, (result) => {
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
          refreshStatus();
        });
      };
      document.getElementById("s5_forward").onclick = () => mark("forward");
      document.getElementById("s5_reverse").onclick = () => mark("reverse");
      document.getElementById("s5_clearForward").onclick = () => clear("forward");
      document.getElementById("s5_clearReverse").onclick = () => clear("reverse");
      document.getElementById("s5_skip").onclick = () => {
        const resultEl = document.getElementById("s5_result");
        const t = state.telemetry;
        if (t.softLimitFwdEn || t.softLimitRevEn) {
          running(resultEl, "Clearing any limits already set…");
          runTest("clearLimit", { which: "both" }, (result) => {
            resultEl.innerHTML = checkResultHtml(result.pass, result.message);
            refreshStatus();
            setStepResult(4, true);
          });
          return;
        }
        setStepResult(4, true);
      };
      refreshStatus();
    },
  },
  {
    title: "5. Neutral mode",
    body: () => `
      <h2>Coast or brake?</h2>
      <p class="prompt">What should the motor do with no command? Rollers are normally Coast; things that should hold their position are normally Brake. It's your choice either way.</p>
      <div class="row">
        <button id="s6_coast" class="${state.reg.neutralMode === "Coast" ? "selected" : ""}">Coast</button>
        <button id="s6_brake" class="${state.reg.neutralMode === "Brake" ? "selected" : ""}">Brake</button>
      </div>
      <div id="s6_result"></div>`,
    wire: () => {
      const choose = (mode) => {
        const resultEl = document.getElementById("s6_result");
        running(resultEl, "Setting…");
        runTest("setNeutralMode", { mode }, (result) => {
          if (result.pass) {
            state.reg.neutralMode = mode;
            document.getElementById("s6_coast").classList.toggle("selected", mode === "Coast");
            document.getElementById("s6_brake").classList.toggle("selected", mode === "Brake");
          }
          setStepResult(5, result.pass);
          resultEl.innerHTML = checkResultHtml(result.pass, result.message);
        });
      };
      document.getElementById("s6_coast").onclick = () => choose("Coast");
      document.getElementById("s6_brake").onclick = () => choose("Brake");
    },
  },
  {
    title: "6. Find kS / kG",
    body: () => {
      const isGravity = state.reg.gravityType !== "none";
      return `
      <h2>${isGravity ? "Gravity feedforward (kG)" : "Static feedforward (kS)"}</h2>
      <p class="prompt">${isGravity
        ? "kG is the voltage needed to just barely hold this mechanism still against gravity. (kS, static friction, only matters for a non-gravity mechanism, so it isn't measured here.)"
        : "kS is the minimum voltage needed to just barely get this mechanism moving at all, against its own static friction. (kG, gravity feedforward, only matters for a mechanism gravity acts on, so it isn't measured here.)"}
      The robot ramps voltage up on its own and reports the point the mechanism first moves.</p>
      ${state.reg.gravityType === "Arm_Cosine" ? `<p class="prompt"><b>Before running this:</b> prop the arm up at position zero using something fixed — a block, a stand, anything that isn't your hands. Once it overcomes gravity it can move suddenly, so it needs to be resting on something solid, not held, while this runs.</p>` : ""}
      <button class="big" id="s7_run">Run search</button>
      <div id="s7_result"></div>`;
    },
    wire: () => {
      document.getElementById("s7_run").onclick = () => {
        const resultEl = document.getElementById("s7_result");
        waitForEnabledThen(resultEl, () => {
          running(resultEl, "Searching…");
          runTest("findStaticOrGravityFF", {}, (result) => {
            if (!result.pass) {
              resultEl.innerHTML = checkResultHtml(false, result.message);
              setStepResult(6, false);
              return;
            }
            const which = state.reg.gravityType === "none" ? "kS" : "kG";
            state.gains[which] = result.foundVolts;
            sendGains();
            setStepResult(6, true);
            resultEl.innerHTML = checkResultHtml(true, `${which} = ${result.foundVolts}V.`);
          });
        });
      };
    },
  },
  {
    title: "7. Find kV / kA",
    body: () => `
      <h2>Velocity / acceleration feedforward</h2>
      <p class="prompt">The robot runs a short voltage step and computes kV/kA from the measured motion — fully automatic.</p>
      <button class="big" id="s8_run">Run measurement</button>
      <div id="s8_result"></div>`,
    wire: () => {
      document.getElementById("s8_run").onclick = () => {
        const gravityTerm = state.reg.gravityType === "none" ? state.gains.kS : state.gains.kG;
        const Vo = 3 + gravityTerm;
        const resultEl = document.getElementById("s8_result");
        waitForEnabledThen(resultEl, () => {
          running(resultEl, "Running for 1.5s…");
          runTest("voltageStep", { volts: Vo, durationSec: 1.5 }, (result) => {
            const kV = (Vo - gravityTerm) / result.maxVel;
            const kA = (Vo - gravityTerm) / result.maxAccel;
            const valid = Number.isFinite(kV) && Number.isFinite(kA) && kV > 0;
            if (!valid) {
              resultEl.innerHTML = checkResultHtml(false, "Measured velocity/acceleration too small — re-run or raise the voltage limit.");
              setStepResult(7, false);
              return;
            }
            state.gains.kV = Number(kV.toFixed(4));
            state.gains.kA = Number(kA.toFixed(4));
            sendGains();
            state.reg.mmCruise = (result.maxVel * 0.8).toFixed(3);
            state.reg.mmAccel = (result.maxAccel * 0.8).toFixed(3);
            setStepResult(7, true);
            resultEl.innerHTML = checkResultHtml(true, `kV = ${state.gains.kV}, kA = ${state.gains.kA} (max velocity ${result.maxVel.toFixed(3)} rot/s, max accel ${result.maxAccel.toFixed(3)} rot/s²).`);
          });
        });
      };
    },
  },
  {
    title: "8. Motion Magic speed",
    body: () => `
      <h2>How fast should it travel?</h2>
      <p class="prompt">This is your call, not a measurement — pre-filled with a conservative default from the last step.</p>
      <div class="row">
        <label>Cruise velocity (rot/s)<input type="number" step="any" id="s9_cv" /></label>
        <label>Acceleration (rot/s²)<input type="number" step="any" id="s9_acc" /></label>
      </div>
      <button class="big" id="s9_apply">Apply</button>
      <div id="s9_result"></div>`,
    wire: () => {
      bindPersisted("s9_cv", "mmCruise");
      bindPersisted("s9_acc", "mmAccel");
      document.getElementById("s9_apply").onclick = () => {
        state.mm.cruiseVelocity = Number(state.reg.mmCruise);
        state.mm.acceleration = Number(state.reg.mmAccel);
        sendMotionMagicConfig();
        setStepResult(8, true);
        document.getElementById("s9_result").innerHTML = checkResultHtml(true, "Sent. Verified together with kP next.");
      };
    },
  },
  {
    title: "9. Auto-tune kP",
    body: () => `
      <h2>Position gain</h2>
      <p class="prompt">The robot runs a bounded search by itself and backs off automatically the instant it oscillates. Keep a hand near disable.</p>
      <label>Test target position (small, rotations)<input type="number" step="any" id="s10_target" /></label>
      <button class="big" id="s10_run">Run auto kP search</button>
      <div id="s10_result"></div>`,
    wire: () => {
      bindPersisted("s10_target", "kpTarget");
      document.getElementById("s10_run").onclick = () => {
        const target = Number(state.reg.kpTarget);
        const resultEl = document.getElementById("s10_result");
        waitForEnabledThen(resultEl, () => {
          running(resultEl, "Searching — watch the mechanism…");
          runTest("autoTuneKP", { targetPositionRotations: target }, (result) => {
            // The robot bridge manages kP itself while the search runs (via its own Slot0 apply)
            // and ignores this "gains" topic entirely for that duration - only sync it back here,
            // once the search is done, so the dashboard's own state reflects the final value.
            if (result.finalKP !== undefined) {
              state.gains.kP = result.finalKP;
              sendGains();
            }
            setStepResult(9, result.pass);
            resultEl.innerHTML = checkResultHtml(result.pass, `[${result.diagnosis}] ${result.message}`);
          });
        });
      };
    },
  },
  {
    title: "10. Generate constants",
    body: () => `
      <h2>Copy-paste result</h2>
      <p class="prompt">Paste this into <code>case COMP -&gt;</code> in the mechanism's <code>*Constants.java</code> yourself — nothing here edits code directly.</p>
      <textarea readonly id="s11_out"></textarea>
      <button id="s11_refresh">Refresh</button>`,
    wire: () => {
      const refresh = () => {
        const g = state.gains;
        const mm = state.mm;
        document.getElementById("s11_out").value =
          `public static final PIDGains GAINS =\n` +
          `    switch (Constants.getRobotType()) {\n` +
          `      case COMP -> new PIDGains(${g.kP}, ${g.kI}, ${g.kD}, ${g.kS}, ${g.kV}, ${g.kA}, ${g.kG});\n` +
          `      ...\n    };\n\n` +
          `public static final MotionMagicConfig MOTION_MAGIC_CONFIG =\n` +
          `    switch (Constants.getRobotType()) {\n` +
          `      case COMP -> new MotionMagicConfig(${mm.acceleration}, ${mm.cruiseVelocity});\n` +
          `      ...\n    };\n\n` +
          `// Gear ratio used in this tuning session: ${state.gearRatio}\n` +
          `// Gravity type: ${state.reg.gravityType}`;
      };
      document.getElementById("s11_refresh").onclick = refresh;
      refresh();
    },
  },
];

function pollForRegistration(resultEl) {
  let tries = 0;
  const interval = setInterval(() => {
    tries++;
    const t = state.telemetry;
    if (t.registered && t.connected) {
      clearInterval(interval);
      setStepResult(0, true);
      let msg = "Connected" + (t.simulated ? " (simulated)." : ".");
      if (t.simulated) {
        msg += t.knownInCode
          ? ` This CAN ID is already used by "${t.knownAsName}" in code — simulated physics is still a generic placeholder, not that mechanism's real plant.`
          : " This CAN ID wasn't found among any motor already defined in code, so simulated physics is a generic placeholder — treat sim results as a dry run of the tool, not real tuning numbers.";
      }
      resultEl.innerHTML = checkResultHtml(true, msg);
    } else if (t.setupError) {
      clearInterval(interval);
      setStepResult(0, false);
      resultEl.innerHTML = checkResultHtml(false, t.setupError);
    } else if (tries > 15) {
      clearInterval(interval);
      setStepResult(0, false);
      resultEl.innerHTML = checkResultHtml(false, "No response after 4.5s — check the connection and Constants.AUTOTUNER_TUNING_MODE.");
    }
  }, 300);
}

function setStepResult(index, pass) {
  const previouslyDone = state.stepStatus[index] === "done";
  state.stepStatus[index] = pass ? "done" : "failed";
  if (!pass) {
    renderStepList();
    return;
  }
  const isFrontier = index === state.highestUnlocked;
  const isRedo = previouslyDone && index < state.highestUnlocked;
  if (isRedo) {
    // Redoing an already-completed step - whatever came after it may no longer be valid against
    // the new value, so those steps have to be redone rather than silently left as-is.
    for (let i = index + 1; i < STEPS.length; i++) delete state.stepStatus[i];
    state.highestUnlocked = index + 1;
  } else if (isFrontier) {
    state.highestUnlocked = index + 1;
  }
  // Advance into the next step for either case above - previously a redo from further back
  // updated all this state but never actually moved the view forward, leaving the step's own
  // "Next"-equivalent action looking like it did nothing.
  if ((isFrontier || isRedo) && index < STEPS.length - 1) {
    state.stepIndex = index + 1;
    renderStepBody();
  }
  renderConfigSummary();
  renderStepList();
}

function renderStepList() {
  const list = document.getElementById("stepList");
  list.innerHTML = STEPS.map((s, i) => {
    const status = state.stepStatus[i] ?? "";
    const locked = i > state.highestUnlocked;
    const active = i === state.stepIndex ? "active" : "";
    return `<div class="stepLink ${active} ${status} ${locked ? "locked" : ""}" data-index="${i}">${s.title}</div>`;
  }).join("");
  list.querySelectorAll(".stepLink").forEach((el) => {
    const i = Number(el.dataset.index);
    if (i > state.highestUnlocked) return;
    el.onclick = () => {
      state.stepIndex = i;
      renderStepList();
      renderStepBody();
    };
  });
}

function renderStepBody() {
  if (state.enableWaitInterval) {
    clearInterval(state.enableWaitInterval);
    state.enableWaitInterval = null;
  }
  const step = STEPS[state.stepIndex];
  const body = document.getElementById("stepBody");
  body.innerHTML = step.body();
  step.wire(body);
  updateGraphHeader();
  drawPlot();
}

// ---------------- Boot ----------------

connect();
document.getElementById("estopBtn").onchange = (e) => {
  state.nt?.setValue(topic("estop"), e.target.checked);
};
bindPersisted("simPositionInput", "simPosition");
document.getElementById("simPositionSet").onclick = () => {
  const positionRotations = Number(state.reg.simPosition);
  if (!Number.isFinite(positionRotations)) return;
  runTest("setSimPosition", { positionRotations }, () => {});
};

wirePlotInteraction();
renderStepList();
renderStepBody();
renderTelemetry();
