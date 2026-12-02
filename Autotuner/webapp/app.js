// Autotuner wizard UI. Drives the human through PROCESS.md step by step.
//
// Design rule: the robot bridge runs every test start-to-finish and does all
// the arithmetic (gear-ratio cross-check, kS/kG search, kV/kA from measured
// velocity/acceleration, the kP ladder search) — see NT_SCHEMA.md. This file
// only ever asks the person at the robot to (a) provide a genuine one-time
// input a test needs, or (b) answer a single yes/no double-check for
// something that needs eyes on the physical mechanism. It never asks them to
// transcribe a measurement or compute a constant themselves.
//
// Steps unlock in order: you can't jump ahead to a step whose predecessor
// hasn't passed its check yet.

const state = {
  nt: null,
  mechKey: "",
  gravityType: "none",
  gearRatio: null,
  voltLimit: 5,
  gains: { kP: 0, kI: 0, kD: 0, kS: 0, kV: 0, kA: 0, kG: 0 },
  mm: { cruiseVelocity: 0, acceleration: 0 },
  nextRequestId: 1,
  pendingRequestId: null,
  pendingCallback: null,
  telemetry: {
    pos: null, vel: null, accel: null, volts: null, current: null, raw: null,
    registered: false, connected: false, expectedGearRatio: null,
    softLimitFwd: null, softLimitRev: null, softLimitFwdEn: null, softLimitRevEn: null,
  },
  history: [],
  stepIndex: 0,
  stepStatus: {}, // index -> 'done' | 'failed'
  highestUnlocked: 0,
};

const topic = (name) => `/Autotuner/${state.mechKey}/${name}`;

// ---------------- NT wiring ----------------

function connect() {
  const hostAndPort = document.getElementById("ntHost").value.trim();
  if (state.nt) state.nt.disconnect();

  state.nt = new NT4.Client("Autotuner", () => {}, onValue, onConnected, onDisconnected);
  state.nt.connect(hostAndPort);
}

function onConnected() {
  setConnStatus(true);
  state.nt.subscribe(["/Autotuner"], { prefix: true });
  republish();
}

function onDisconnected() {
  setConnStatus(false);
}

function republish() {
  if (!state.nt || !state.nt.isConnected || !state.mechKey) return;
  state.nt.publishTopic(topic("controlMode"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("voltageCommandVolts"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("targetPositionRotations"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("gains"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("motionMagicConfig"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("voltLimit"), NT4.TYPE.DOUBLE);
  state.nt.publishTopic(topic("runTestRequest"), NT4.TYPE.STRING);
  state.nt.publishTopic(topic("estop"), NT4.TYPE.BOOLEAN);
  setControlMode("Disabled");
  sendVoltLimit();
}

function onValue(name, value) {
  const prefix = `/Autotuner/${state.mechKey}/`;
  if (!name.startsWith(prefix)) return;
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
    case "expectedGearRatio": t.expectedGearRatio = value; break;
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

function sendVoltLimit() {
  state.nt?.setValue(topic("voltLimit"), state.voltLimit);
}

function sendGains() {
  state.nt?.setValue(topic("gains"), JSON.stringify(state.gains));
}

function sendMotionMagicConfig() {
  state.nt?.setValue(topic("motionMagicConfig"), JSON.stringify(state.mm));
}

/** Runs one scripted test on the robot and calls onResult once with the parsed JSON result. */
function runTest(kind, params, onResult) {
  const requestId = state.nextRequestId++;
  state.pendingRequestId = requestId;
  state.pendingCallback = onResult;
  state.nt?.setValue(topic("runTestRequest"), JSON.stringify({ requestId, kind, ...params }));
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
  const fmt = (v) => (v === null || v === undefined ? "—" : Number(v).toFixed(4));
  document.getElementById("tPos").textContent = fmt(t.pos);
  document.getElementById("tVel").textContent = fmt(t.vel);
  document.getElementById("tAccel").textContent = fmt(t.accel);
  document.getElementById("tVolts").textContent = fmt(t.volts);
  document.getElementById("tCurrent").textContent = fmt(t.current);
  document.getElementById("tRaw").textContent = fmt(t.raw);
  document.getElementById("registeredHint").style.display = t.registered ? "none" : "block";
}

function drawPlot() {
  const canvas = document.getElementById("plot");
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (state.history.length < 2) return;

  for (const { key, color } of [{ key: "vel", color: "#4da3ff" }, { key: "volts", color: "#3ecf7a" }]) {
    const values = state.history.map((h) => h[key]).filter((v) => v !== null && v !== undefined);
    if (values.length < 2) continue;
    const min = Math.min(...values);
    const max = Math.max(...values);
    const range = max - min || 1;

    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    state.history.forEach((h, i) => {
      const v = h[key];
      if (v === null || v === undefined) return;
      const x = (i / (state.history.length - 1)) * canvas.width;
      const y = canvas.height - ((v - min) / range) * canvas.height;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
}

// ---------------- Steps (mirrors PROCESS.md) ----------------

function checkResultHtml(pass, message) {
  return `<div class="checkResult ${pass ? "pass" : "fail"}">${pass ? "✓ PASS" : "✗ FAIL"} — ${message}</div>`;
}

function yesNoConfirm(container, question, onAnswer) {
  container.innerHTML += `
    <div class="confirmBox">
      <p>${question}</p>
      <button id="confirmYes">Yes</button>
      <button id="confirmNo" class="secondary">No</button>
    </div>`;
  document.getElementById("confirmYes").onclick = () => onAnswer(true);
  document.getElementById("confirmNo").onclick = () => onAnswer(false);
}

const STEPS = [
  {
    title: "0. Identify mechanism",
    body: () => `
      <p>Blink/jog the mechanism. The dashboard already knows this is checking the right CAN device — it's reading live from it below.</p>
      <p>Connected to motor controller: <b>${state.telemetry.connected ? "yes" : "no"}</b></p>
      <button id="s0_check">Check & confirm</button>
      <div id="s0_result"></div>`,
    wire: (body) => {
      document.getElementById("s0_check").onclick = () => {
        if (!state.telemetry.connected) {
          document.getElementById("s0_result").innerHTML = checkResultHtml(false, "Not connected to the motor controller yet — check CAN wiring / mechanism key.");
          setStepResult(0, false);
          return;
        }
        yesNoConfirm(document.getElementById("s0_result"), "It's connected. Did jogging it move the correct mechanism?", (yes) => {
          setStepResult(0, yes);
          document.getElementById("s0_result").innerHTML = checkResultHtml(yes, yes ? "Confirmed." : "Wrong mechanism responded — fix CAN ID/naming before continuing.");
        });
      };
    },
  },
  {
    title: "1. Factory reset & 5V limit",
    body: () => `
      <p>Factory reset the motor controller in Phoenix Tuner first (skip only if intentionally re-tuning a subset).</p>
      <label><input type="checkbox" id="s1_reset" /> Done in Phoenix Tuner</label>
      <button id="s1_apply">Apply 5V limit</button>
      <div id="s1_result"></div>`,
    wire: () => {
      document.getElementById("s1_apply").onclick = () => {
        if (!document.getElementById("s1_reset").checked) {
          document.getElementById("s1_result").innerHTML = checkResultHtml(false, "Confirm the factory reset first.");
          setStepResult(1, false);
          return;
        }
        state.voltLimit = 5;
        sendVoltLimit();
        setStepResult(1, true);
        document.getElementById("s1_result").innerHTML = checkResultHtml(true, "Limit set to ±5V.");
      };
    },
  },
  {
    title: "2. Configure feedback",
    body: () => `
      <p>In Phoenix Tuner: CANcoder → Remote Sensor + offset at true zero, or no CANcoder → gear ratio entered directly. Then move to zero and power-cycle.</p>
      <label><input type="checkbox" id="s2_done" /> Done</label>
      <button id="s2_confirm">Confirm</button>`,
    wire: () => {
      document.getElementById("s2_confirm").onclick = () =>
        setStepResult(2, document.getElementById("s2_done").checked);
    },
  },
  {
    title: "3. Verify gear ratio",
    body: () => `
      <p>Known-good gear ratio from this mechanism's code: <b>${state.telemetry.expectedGearRatio ?? "—"}</b> (read automatically — you don't need to type it).</p>
      <label>Gear ratio as stated by the human<input type="number" step="any" id="s3_ratio" /></label>
      <label>Distance you're about to move it by hand, in mechanism units<input type="number" step="any" id="s3_x" /></label>
      <p class="hint">Click Run, then move the mechanism by hand through that distance during the test window.</p>
      <button id="s3_run">Run gear-ratio check</button>
      <div id="s3_result"></div>`,
    wire: () => {
      document.getElementById("s3_run").onclick = () => {
        const statedGearRatio = Number(document.getElementById("s3_ratio").value);
        const expectedUnits = Number(document.getElementById("s3_x").value);
        state.gearRatio = statedGearRatio;
        document.getElementById("s3_result").innerHTML = `<p class="hint">Running — move the mechanism now…</p>`;
        runTest("gearRatioCheck", { statedGearRatio, expectedUnits }, (result) => {
          setStepResult(3, result.pass);
          document.getElementById("s3_result").innerHTML = checkResultHtml(result.pass, result.message);
        });
      };
    },
  },
  {
    title: "4. Zero & direction",
    body: () => `
      <p>The robot will apply a small test voltage itself and report what the sensor saw.</p>
      <button id="s4_run">Run direction & zero test</button>
      <div id="s4_result"></div>`,
    wire: () => {
      document.getElementById("s4_run").onclick = () => {
        document.getElementById("s4_result").innerHTML = `<p class="hint">Running…</p>`;
        runTest("directionCheck", {}, (result) => {
          const resultDiv = document.getElementById("s4_result");
          resultDiv.innerHTML = checkResultHtml(result.pass, result.message);
          if (!result.pass) {
            setStepResult(4, false);
            return;
          }
          yesNoConfirm(
            resultDiv,
            `Sensor reports <b>${result.measuredDirection}</b> motion. Did the mechanism physically move the expected (up/forward) direction?`,
            (yes) => {
              setStepResult(4, yes);
              resultDiv.innerHTML += checkResultHtml(yes, yes ? "Direction confirmed." : "Invert the motor (or the CANcoder, per PROCESS.md) and re-run.");
            }
          );
        });
      };
    },
  },
  {
    title: "5. Soft limits",
    body: () => `
      <p>Read directly from the motor controller:</p>
      <ul>
        <li>Forward: ${state.telemetry.softLimitFwd ?? "—"} (${state.telemetry.softLimitFwdEn ? "enabled" : "disabled"})</li>
        <li>Reverse: ${state.telemetry.softLimitRev ?? "—"} (${state.telemetry.softLimitRevEn ? "enabled" : "disabled"})</li>
      </ul>
      <button id="s5_refresh" class="secondary">Refresh from controller</button>
      <div id="s5_confirmArea"></div>`,
    wire: () => {
      document.getElementById("s5_refresh").onclick = () => runTest("refreshConfig", {}, () => renderStepBody());
      yesNoConfirm(document.getElementById("s5_confirmArea"), "Did you measure the true mechanical extremes by hand, and do these limits sit just inside them?", (yes) => {
        setStepResult(5, yes);
        document.getElementById("s5_confirmArea").innerHTML += checkResultHtml(yes, yes ? "Confirmed." : "Adjust soft limits in Tuner, then refresh.");
      });
    },
  },
  {
    title: "6. Find kS / kG (automatic)",
    body: () => `
      <p>The robot ramps voltage up on its own and reports the point the mechanism first moves — that's kS (no gravity) or kG (gravity-affected), per the gravity type selected above.</p>
      <button id="s6_run">Run automatic search</button>
      <div id="s6_result"></div>`,
    wire: () => {
      document.getElementById("s6_run").onclick = () => {
        document.getElementById("s6_result").innerHTML = `<p class="hint">Searching…</p>`;
        runTest("findStaticOrGravityFF", {}, (result) => {
          const resultDiv = document.getElementById("s6_result");
          if (!result.pass) {
            resultDiv.innerHTML = checkResultHtml(false, result.message);
            setStepResult(6, false);
            return;
          }
          const which = state.gravityType === "none" ? "kS" : "kG";
          state.gains[which] = result.foundVolts;
          sendGains();
          resultDiv.innerHTML = checkResultHtml(true, `${which} = ${result.foundVolts}V (found automatically).`);
          yesNoConfirm(resultDiv, "Watching it now: did it just barely move/hold, rather than accelerate away?", (yes) => {
            setStepResult(6, yes);
            resultDiv.innerHTML += checkResultHtml(yes, yes ? "Recorded." : "Re-run — threshold was too high.");
          });
        });
      };
    },
  },
  {
    title: "7. Find kV / kA (automatic)",
    body: () => `
      <p>Run voltage: <b>${(3 + (state.gravityType === "none" ? state.gains.kS : state.gains.kG)).toFixed(2)}V</b> (computed automatically as 3 + ${state.gravityType === "none" ? "kS" : "kG"}).</p>
      <button id="s7_run">Run kV/kA measurement</button>
      <div id="s7_result"></div>`,
    wire: () => {
      document.getElementById("s7_run").onclick = () => {
        const gravityTerm = state.gravityType === "none" ? state.gains.kS : state.gains.kG;
        const Vo = 3 + gravityTerm;
        document.getElementById("s7_result").innerHTML = `<p class="hint">Running for 1.5s…</p>`;
        runTest("voltageStep", { volts: Vo, durationSec: 1.5 }, (result) => {
          const resultDiv = document.getElementById("s7_result");
          const kV = (Vo - gravityTerm) / result.maxVel;
          const kA = (Vo - gravityTerm) / result.maxAccel;
          const valid = Number.isFinite(kV) && Number.isFinite(kA) && kV > 0;
          if (!valid) {
            resultDiv.innerHTML = checkResultHtml(false, "Measured velocity/acceleration too small to compute from — re-run or raise the run voltage.");
            setStepResult(7, false);
            return;
          }
          state.gains.kV = Number(kV.toFixed(4));
          state.gains.kA = Number(kA.toFixed(4));
          sendGains();
          resultDiv.innerHTML = checkResultHtml(true, `Measured max velocity ${result.maxVel.toFixed(4)} rot/s, max accel ${result.maxAccel.toFixed(4)} rot/s² → computed kV = ${state.gains.kV}, kA = ${state.gains.kA}.`);
          yesNoConfirm(resultDiv, "Does that look like a reasonable run (no stall, no hitting a hard stop)?", (yes) => {
            setStepResult(7, yes);
            resultDiv.innerHTML += checkResultHtml(yes, yes ? "Recorded." : "Re-run — something looked off.");
          });
        });
      };
    },
  },
  {
    title: "8. Motion Magic cruise/accel (your choice)",
    body: () => `
      <p>This is a design choice, not a measurement — how fast you want this mechanism to travel.</p>
      <div class="row">
        <label>Cruise velocity (rot/s)<input type="number" step="any" id="s8_cv" /></label>
        <label>Acceleration (rot/s²)<input type="number" step="any" id="s8_acc" /></label>
      </div>
      <button id="s8_apply">Apply</button>
      <div id="s8_result"></div>`,
    wire: () => {
      document.getElementById("s8_apply").onclick = () => {
        state.mm.cruiseVelocity = Number(document.getElementById("s8_cv").value);
        state.mm.acceleration = Number(document.getElementById("s8_acc").value);
        sendMotionMagicConfig();
        setStepResult(8, true);
        document.getElementById("s8_result").innerHTML = checkResultHtml(true, "Sent. The kP step verifies this together with kP.");
      };
    },
  },
  {
    title: "9. Auto-tune kP & verify",
    body: () => `
      <p>The robot runs a bounded search by itself: starts small, doubles kP on steady-state error, halves and stops the moment it oscillates.</p>
      <label>Test target position (small, rotations)<input type="number" step="any" id="s9_target" value="0.5" /></label>
      <p class="hint">Hand near disable.</p>
      <button id="s9_run">Run auto kP search</button>
      <div id="s9_result"></div>`,
    wire: () => {
      document.getElementById("s9_run").onclick = () => {
        const target = Number(document.getElementById("s9_target").value);
        document.getElementById("s9_result").innerHTML = `<p class="hint">Searching — watch the mechanism…</p>`;
        runTest("autoTuneKP", { targetPositionRotations: target }, (result) => {
          if (result.finalKP !== undefined) {
            state.gains.kP = result.finalKP;
          }
          setStepResult(9, result.pass);
          document.getElementById("s9_result").innerHTML = checkResultHtml(
            result.pass,
            `[${result.diagnosis}] ${result.message}`
          );
        });
      };
    },
  },
  {
    title: "10. Generate constants",
    body: () => `
      <p>Copy-paste this into <code>case COMP -&gt;</code> in the mechanism's <code>*Constants.java</code> — do not edit that file directly from here, it's outside Autotuner/.</p>
      <textarea readonly id="s10_out"></textarea>
      <button id="s10_refresh">Refresh</button>`,
    wire: () => {
      const refresh = () => {
        const g = state.gains;
        const mm = state.mm;
        document.getElementById("s10_out").value =
          `public static final PIDGains GAINS =\n` +
          `    switch (Constants.getRobotType()) {\n` +
          `      case COMP -> new PIDGains(${g.kP}, ${g.kI}, ${g.kD}, ${g.kS}, ${g.kV}, ${g.kA}, ${g.kG});\n` +
          `      ...\n    };\n\n` +
          `public static final MotionMagicConfig MOTION_MAGIC_CONFIG =\n` +
          `    switch (Constants.getRobotType()) {\n` +
          `      case COMP -> new MotionMagicConfig(${mm.acceleration}, ${mm.cruiseVelocity});\n` +
          `      ...\n    };\n\n` +
          `// Gear ratio used in this tuning session: ${state.gearRatio}\n` +
          `// Gravity type: ${state.gravityType}`;
      };
      document.getElementById("s10_refresh").onclick = refresh;
      refresh();
    },
  },
];

function setStepResult(index, pass) {
  state.stepStatus[index] = pass ? "done" : "failed";
  if (pass && index === state.highestUnlocked && index < STEPS.length - 1) {
    state.highestUnlocked = index + 1;
    state.stepIndex = index + 1;
    renderStepBody();
  }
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
    if (i > state.highestUnlocked) return; // locked — no click handler
    el.onclick = () => {
      state.stepIndex = i;
      renderStepList();
      renderStepBody();
    };
  });
}

function renderStepBody() {
  const step = STEPS[state.stepIndex];
  const body = document.getElementById("stepBody");
  body.innerHTML = `<h2>${step.title}</h2>${step.body()}`;
  step.wire(body);
}

// ---------------- Boot ----------------

document.getElementById("connectBtn").onclick = connect;
document.getElementById("mechKey").oninput = (e) => {
  state.mechKey = e.target.value.trim();
  republish();
};
document.getElementById("gravityType").onchange = (e) => {
  state.gravityType = e.target.value;
};
document.getElementById("estopBtn").onchange = (e) => {
  state.nt?.setValue(topic("estop"), e.target.checked);
};

renderStepList();
renderStepBody();
renderTelemetry();
