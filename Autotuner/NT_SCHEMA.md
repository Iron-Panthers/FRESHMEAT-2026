# Autotuner NetworkTables Schema

The dashboard talks to NetworkTables over the standard NT4 WebSocket
(`ws://<host>:5810/nt/<identity>`) — the exact same port Glass, Elastic,
AdvantageScope, and OutlineViewer use. No custom bridge is needed for the
*transport*; this document just defines the topic names a future robot-side
bridge subsystem should publish/subscribe so the dashboard has real data to
show. Nothing in this schema is implemented on the robot yet — see the
README's "needs your permission" section.

All topics live under the `/Autotuner` table, namespaced per mechanism by a
human-chosen key (e.g. `IntakePivot`, `ShooterRollers`) so multiple
mechanisms can be registered without collisions.

## Robot → Dashboard (published by the robot-side bridge)

| Topic | Type | Meaning |
|---|---|---|
| `/Autotuner/<mech>/positionRotations` | double | Mechanism position, in mechanism rotations (post gear-ratio). |
| `/Autotuner/<mech>/velocityRotPerSec` | double | Mechanism velocity. |
| `/Autotuner/<mech>/accelRotPerSecSq` | double | Mechanism acceleration (differentiate velocity if not natively available). |
| `/Autotuner/<mech>/appliedVolts` | double | Actual voltage currently applied to the motor. |
| `/Autotuner/<mech>/supplyCurrentAmps` | double | Supply current draw. |
| `/Autotuner/<mech>/rawSensorRotations` | double | Pre-gear-ratio sensor reading (for the gear-ratio verification check). |
| `/Autotuner/<mech>/lastTestResult` | string (JSON) | Result of the most recently requested test run — see below. |
| `/Autotuner/<mech>/registered` | boolean | True once the robot-side bridge for this mechanism key is live, so the dashboard can tell "no data" apart from "not wired up yet". |
| `/Autotuner/<mech>/connected` | boolean | Live CAN status-signal health (`BaseStatusSignal.refreshAll(...).isOK()`), refreshed every tick. |
| `/Autotuner/<mech>/expectedGearRatio` | double | The known-good gear ratio from this mechanism's own `*Constants.java`, set once in `AutotunerBridgeConstants` when registering it — lets the dashboard cross-check the human-stated ratio automatically instead of asking them to also type the code's value. |
| `/Autotuner/<mech>/softLimitForwardRotations`, `.../softLimitReverseRotations`, `.../softLimitForwardEnabled`, `.../softLimitReverseEnabled` | double / double / boolean / boolean | Soft limits actually configured on the motor controller, read directly from it (read once at boot; re-read on demand via the `refreshConfig` test) — the dashboard shows these instead of asking the human to re-enter what they set in Tuner. |

## Dashboard → Robot (written by the dashboard, read by the robot-side bridge)

| Topic | Type | Meaning |
|---|---|---|
| `/Autotuner/<mech>/controlMode` | string | One of `Disabled`, `VoltageOut`, `MotionMagicVelocity`. Robot must default to `Disabled` on connect/restart — never resume a previous command. |
| `/Autotuner/<mech>/voltageCommandVolts` | double | Target voltage when `controlMode == VoltageOut`. |
| `/Autotuner/<mech>/targetPositionRotations` | double | Target position when `controlMode == MotionMagicVelocity`. |
| `/Autotuner/<mech>/gains` | string (JSON: `{kP,kI,kD,kS,kV,kA,kG}`) | Live gains to push into Slot 0 for testing. |
| `/Autotuner/<mech>/motionMagicConfig` | string (JSON: `{cruiseVelocity,acceleration}`) | Live Motion Magic config for testing. |
| `/Autotuner/<mech>/gearRatio` | double | Sensor-to-mechanism ratio currently being tested. |
| `/Autotuner/<mech>/voltLimit` | double | Symmetric voltage limit (±) currently in effect — dashboard should default this to 5 per Step 1 of PROCESS.md and require an explicit raise. |
| `/Autotuner/<mech>/runTestRequest` | string (JSON) | A request to run one of the scripted checks below. Robot bridge watches for changes (e.g. include a monotonically increasing `requestId`) and executes once.|
| `/Autotuner/<mech>/estop` | boolean | Dashboard-side panic button. Robot bridge must treat `true` as "immediately go to `Disabled`, zero voltage" regardless of anything else on this table. |

## `runTestRequest` / `lastTestResult` shapes

Every test is started, run to completion, and judged by the robot-side
bridge — the dashboard only ever sends the one-time inputs a test genuinely
needs (a stated gear ratio, a target position) and displays the result. It
never asks the human to transcribe a measurement or compute a feedforward
constant by hand.

```jsonc
// runTestRequest
{
  "requestId": 7,
  "kind": "gearRatioCheck" | "directionCheck" | "voltageStep"
        | "findStaticOrGravityFF" | "motionMagicStep" | "autoTuneKP" | "refreshConfig",
  // gearRatioCheck: { "statedGearRatio": 12.0, "expectedUnits": 1.0 } — bridge cross-checks
  //   statedGearRatio against expectedGearRatio itself before even running the hand-move test.
  // directionCheck: no params — bridge applies its own small test voltage and reports both the
  //   zero-position check and the measured direction; dashboard still asks the human to confirm
  //   the physical motion matched, since that part needs eyes on the mechanism.
  // voltageStep: { "volts": 1.0, "durationSec": 1.0 } — reports maxVel/maxAccel as plain numbers;
  //   the dashboard computes kV/kA from them, the human never enters V or A.
  // findStaticOrGravityFF: no params — bridge ramps voltage up on its own and reports the volts
  //   at which the mechanism started moving (this *is* kS or kG, rounded).
  // motionMagicStep: { "targetPositionRotations": 2.0 }
  // autoTuneKP: { "targetPositionRotations": 0.5 } — bridge runs a bounded ladder search (double
  //   kP on steady-state error, halve and stop on oscillation) and reports the kP it settled on.
  // refreshConfig: no params — re-reads soft limits from the motor controller.
}

// lastTestResult — fields vary by kind; "pass" and "message" are always present, numeric
// measurements (measuredRotations, maxVel, maxAccel, foundVolts, finalError, finalKP, diagnosis,
// trials, ...) are always flat top-level fields so the dashboard can use them directly.
{
  "requestId": 7,
  "kind": "findStaticOrGravityFF",
  "pass": true,
  "foundVolts": 0.14,
  "message": "Mechanism started moving at 0.14V."
}
```

## Safety notes for whoever implements the robot-side bridge

- Honor `voltLimit` and `estop` unconditionally, before anything else.
- Default `controlMode` to `Disabled` on every code restart — don't persist
  a previous test's command across a reboot.
- This bridge should almost certainly refuse to run outside `Test`/`Disabled`
  robot mode, to avoid a tuning command fighting with autonomous/teleop
  commands from the rest of the robot code.
