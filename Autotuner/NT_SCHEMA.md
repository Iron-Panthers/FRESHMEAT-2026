# Autotuner NetworkTables Schema

The dashboard talks to NetworkTables over the standard NT4 WebSocket
(`ws://<host>:5810/nt/<identity>`) — the exact same port Glass, Elastic,
AdvantageScope, and OutlineViewer use.

All topics live under the `/Autotuner` table, namespaced per mechanism by a
key the dashboard makes up when you register one (e.g. `IntakePivot`). There
is no code-side list of mechanisms — `AutotunerBridge` discovers a new key
the first time it sees a `setupRequest` published under it (see below), so
registering a mechanism never requires touching or redeploying code. The one
and only code-side touch point is the `AUTOTUNER_TUNING_MODE` safety switch
in `Constants.java` — which also requires the robot to be enabled in
**Teleop**, not Test (see `Autotuner/README.md`'s "Known limitation" section).

**Design rule the whole schema follows:** the robot does everything it can
do itself (factory reset, current limits, feedback config, neutral mode,
kS/kG/kV/kA/kP). A human is only ever asked for (a) a genuine design choice
(gear ratio, gravity type, cruise velocity, coast vs. brake) or (b) to
physically move the mechanism by hand — nothing here applies voltage to find
a direction, a follower's alignment, or a soft limit; moving a mechanism by
hand is safer and easier than guessing a voltage, so every one of those
checks is hand-move-based instead.

## Registration — Dashboard → Robot, before anything else exists

| Topic | Type | Meaning |
|---|---|---|
| `/Autotuner/isSimulation` | boolean | **Global, not per-mechanism** — published unconditionally as soon as the bridge subsystem exists, before any mechanism is registered. Lets the dashboard ask for a sim-only moment of inertia at Step 0 instead of guessing. |
| `/Autotuner/robotEnabled` | boolean | **Global, not per-mechanism** — true iff `AUTOTUNER_TUNING_MODE` is on and the robot is actually enabled in Teleop right now, published every tick regardless of whether anything is registered. The dashboard reads this directly instead of asking the human to self-report that they've enabled the robot - see "Safety notes" below. |
| `/Autotuner/<mech>/setupRequest` | string (JSON) | One-time *minimal* mechanism description — just the leader motor. Seeing this for an unknown key is what causes the bridge to build the hardware handle (with a factory reset) for it. See shape below. |
| `/Autotuner/<mech>/registered` | boolean | True once the bridge has successfully built this mechanism. False (with `setupError` explaining why) if `AUTOTUNER_TUNING_MODE` is off or construction failed. Registering only needs the tuning switch on, not the robot enabled - building the hardware handle and reading back `connected` both work over CAN regardless of enable state. |
| `/Autotuner/<mech>/setupError` | string | Empty on success; otherwise why registration failed/was refused. |
| `/Autotuner/<mech>/simulated` | boolean | True when running in simulation — the dashboard uses this to skip questions that need eyes/hands on a physical mechanism. |
| `/Autotuner/<mech>/knownInCode` | boolean | True if this CAN ID was already claimed by a real subsystem's `Constants` file via `CANWatchdogConstants.CAN.at(...)`. Doesn't change any behavior — just tells the human whether simulated physics is a true placeholder (unknown ID) or still a placeholder despite the ID belonging to something real (`knownAsName`), since there's no automatic way to borrow that mechanism's actual MOI/physics model yet. |
| `/Autotuner/<mech>/knownAsName` | string | The name that CAN ID is registered under (e.g. `"Intake Pivot"`), empty if `knownInCode` is false. |
| `/Autotuner/<mech>/followers` | string (JSON array) | `[{"canId":35,"aligned":true}, ...]` — every follower added so far and whether it's aligned or opposed, for the dashboard's follower tiles. |

```jsonc
// setupRequest
{
  "canId": 34,
  "canBus": "rio",         // optional, defaults to "rio" (and then uses the no-bus-arg constructor,
                            // matching this project's existing swerve code exactly)
  "gravityType": "none",   // "none" | "Arm_Cosine" | "Elevator_Static"
  "momentOfInertia": 0.05  // optional, sim-only, kg·m² - ignored on real hardware, ignored for
                            // Elevator_Static (which uses mass, not MOI), defaults to a generic
                            // placeholder if omitted or <= 0
}
```

Gear ratio defaults to `1.0` until the hand-move check (below) sets a real
one — there is nothing else to configure at registration time. Followers and
a CANcoder are added afterward, one at a time, through their own requests.

## Robot → Dashboard (telemetry, once registered)

| Topic | Type | Meaning |
|---|---|---|
| `/Autotuner/<mech>/positionRotations` | double | Mechanism position, in mechanism rotations (post gear-ratio). |
| `/Autotuner/<mech>/velocityRotPerSec` | double | Mechanism velocity. |
| `/Autotuner/<mech>/accelRotPerSecSq` | double | Mechanism acceleration (differentiated from velocity). |
| `/Autotuner/<mech>/appliedVolts` | double | Actual voltage currently applied to the motor. |
| `/Autotuner/<mech>/supplyCurrentAmps` | double | Supply current draw (real hardware only — see Simulation below). |
| `/Autotuner/<mech>/rawSensorRotations` | double | Pre-gear-ratio sensor reading (CANcoder if present, else rotor). |
| `/Autotuner/<mech>/configuredGearRatio` | double | The gear ratio currently applied. |
| `/Autotuner/<mech>/connected` | boolean | Live device health. |
| `/Autotuner/<mech>/lastTestResult` | string (JSON) | Result of the most recently requested test run — see below. |
| `/Autotuner/<mech>/softLimitForwardRotations`, `.../softLimitReverseRotations`, `.../softLimitForwardEnabled`, `.../softLimitReverseEnabled` | double / double / boolean / boolean | Soft limits actually configured on the motor controller, read directly from it. |

## Dashboard → Robot (control, once registered)

| Topic | Type | Meaning |
|---|---|---|
| `/Autotuner/<mech>/controlMode` | string | One of `Disabled`, `VoltageOut`, `MotionMagicVelocity`. Robot must default to `Disabled` on registration — never resume a previous command. |
| `/Autotuner/<mech>/voltageCommandVolts` | double | Target voltage when `controlMode == VoltageOut`. |
| `/Autotuner/<mech>/targetPositionRotations` | double | Target position when `controlMode == MotionMagicVelocity`. |
| `/Autotuner/<mech>/gains` | string (JSON: `{kP,kI,kD,kS,kV,kA,kG}`) | Live gains to push into Slot 0 for testing. |
| `/Autotuner/<mech>/motionMagicConfig` | string (JSON: `{cruiseVelocity,acceleration}`) | Live Motion Magic config for testing. |
| `/Autotuner/<mech>/voltLimit` | double | Symmetric voltage limit (±) currently in effect — defaults to 5V automatically at registration. |
| `/Autotuner/<mech>/runTestRequest` | string (JSON) | A request to run one of the checks below. Robot bridge watches for changes (a monotonically increasing `requestId`) and executes once. |
| `/Autotuner/<mech>/estop` | boolean | Dashboard-side panic button. Robot bridge must treat `true` as "immediately go to `Disabled`, zero voltage" regardless of anything else on this table. |

## `runTestRequest` / `lastTestResult` kinds

Instant kinds (answered the same tick, no multi-tick wait):

```jsonc
{ "kind": "refreshConfig" }                              // re-reads soft limits from the controller
{ "kind": "setGearRatio", "gearRatio": 12.3 }            // reapplies feedback config with a corrected ratio
{ "kind": "addCancoder", "cancoderId": 12 }              // adds a CANcoder as remote sensor (1:1 on the mechanism)
{ "kind": "setZeroOffset" }                              // real hardware: pending disable->hold at zero->re-enable (see below); sim: instant
{ "kind": "setNeutralMode", "mode": "Coast" | "Brake" }  // applies MotorOutput.NeutralMode
{ "kind": "markLimit", "which": "forward" | "reverse" }  // real hardware: pending disable->hold at extreme->re-enable (see below); sim: instant
{ "kind": "clearLimit", "which": "forward" | "reverse" | "both" }  // disables that soft limit again
{ "kind": "setSimPosition", "positionRotations": 1.5 }   // sim only - overrides the simulated mechanism's
                                                          // position directly (velocity zeroed), standing in
                                                          // for "moving it by hand" where nothing else can
```

Multi-tick kinds (the bridge runs them over several ticks and reports a result when done):

```jsonc
{ "kind": "handMoveCheck", "gearRatio": 12.0, "expectedUnits": 1.0, "followerCanIds": [35] }
// Responds immediately with a `pending` result instructing the human to disable the robot, move
// the mechanism that far by hand (in sim, via the "Sim position" override instead), then
// re-enable - the bridge only takes the measurement after it has actually seen the robot go
// disabled and come back enabled (never flips enable/disable itself; this works the same in sim
// and on real hardware now that the sim position override makes a real measurement possible).
// One physical move proves the gear ratio, establishes the direction convention (whatever the
// human calls "forward" while doing this defines "positive" from here on), AND determines every
// listed follower's alignment, all from that same move - no reason to repeat it per follower.
// `followerCanIds` is optional; omit or pass [] for a single-motor mechanism. If the magnitude
// matches but the sign doesn't, the bridge flips the motor inversion automatically and reports
// that so the dashboard can ask for a retry (any followers are still resolved and added either
// way, since their alignment doesn't depend on whether the gear ratio check itself passed).
// The result carries a `followers` array: `[{"canId":35,"aligned":true}, ...]` (empty if none
// were given).

{ "kind": "findStaticOrGravityFF" }
// Bridge ramps voltage up on its own (no hand involved - this one IS voltage-driven, since it's
// measuring a threshold, not a direction) and reports the volts at which the mechanism started
// moving - this *is* kS or kG, rounded. Aborts immediately if a marked soft limit is reached
// before a threshold is found.

{ "kind": "voltageStep", "volts": 1.0, "durationSec": 1.0 }
// Reports maxVel/maxAccel as plain numbers; the dashboard computes kV/kA from them. Aborts
// immediately if a marked soft limit is reached.

{ "kind": "motionMagicStep", "targetPositionRotations": 2.0 }
// Rejected upfront if the target is already at or beyond a marked soft limit; aborts mid-run if
// it reaches one anyway.

{ "kind": "autoTuneKP", "targetPositionRotations": 0.5 }
// Bounded ladder search (double kP on steady-state error, halve and stop on oscillation);
// reports the kP it settled on and a "diagnosis" (converged | oscillating | inaccurate |
// tooSlowOrStuck). Same soft-limit rejection/abort behavior as motionMagicStep - the search
// never drives the mechanism past a marked limit regardless of what kP it's trying.
```

`lastTestResult` always has `requestId`, `kind`, `pass`, and `message`;
other fields (`measuredRotations`, `autoInverted`, `canId`, `aligned`,
`foundVolts`, `maxVel`, `maxAccel`, `finalError`, `finalKP`, `diagnosis`,
`trials`, ...) vary by kind and are always flat top-level fields.
`pending: true` can appear instead of a final result for the three
hand-move-based kinds above (`handMoveCheck` - which also resolves any
follower alignment - `setZeroOffset`, `markLimit`), in both sim and on real
hardware - it means the bridge is waiting on a genuine disable->re-enable
cycle before it will finalize, and `message` carries the instruction to show
the human. A `pending` result is never a final answer; expect at least one
more `lastTestResult` for the same `requestId`.
Specifically, two different `pending` messages arrive in order: first "Disable
the robot now to continue." (sent as soon as the request is made, while the
robot is still enabled), then - only once the bridge has actually seen the
robot go disabled - a second `pending` update naming the physical action
itself (move it / hold it at zero / hold it at a limit) plus the reminder to
say "Enabling", wait for "Clear", and re-enable. The bridge deliberately never
tells the human to touch the mechanism before it has confirmed a real
disable.

## Simulation

When `RobotBase.isSimulation()` is true, each registered mechanism gets a
generic physics model — a flywheel (no gravity), single-jointed arm, or
elevator, chosen by `gravityType` and (optionally) a human-entered moment of
inertia — stepped every `AutotunerBridge.periodic()` tick (not
`simulationPeriodic()`, which `CommandScheduler` never calls on registered
subsystems). Position/velocity/applied-volts telemetry comes directly from
that physics model in sim, not from `BaseStatusSignal.refreshAll()` — this
project's sim environment could not be made to reliably answer that
CAN-style status request for a device built this way.

Voltage for the open-loop tests (`voltageStep`, `findStaticOrGravityFF`) is
tracked directly (the commanded value, not read back from
`TalonFXSimState.getMotorVoltage()`, which isn't trustworthy for a
dynamically-registered device). The closed-loop tests (`motionMagicStep`,
`autoTuneKP`) use a Java-side trapezoidal profile + feedforward/PD
controller for the same reason, instead of trusting CTRE's internal Motion
Magic voltage. See `Autotuner/README.md`'s "Sim motion — fixed" section for
the full story. Supply current is not meaningful in sim and reads `0`. Real
hardware never takes any of this path — it always uses the normal
StatusSignal read and CTRE's own real control loops.

Checks that need a human's hands or eyes (`handMoveCheck`, `setZeroOffset`'s
physical holding, `markLimit`'s physical holding) go through the same
`pending` disable->re-enable flow described above in sim as on real
hardware - in sim, the human uses the "Sim position" override (see
`setSimPosition` above) in place of their actual hands. Only the specific
hardware operation each one performs at finalize differs (zeroing the
simulated model's own state vs. `talon.setPosition()`/CANcoder zero; caching
soft-limit fields directly vs. `refresh()`-ing them first), since this
project's sim environment cannot reliably answer a `refresh()`-style CAN
read for a dynamically-constructed device (see "Simulation" above).
Follower alignment specifically is *not* meaningfully testable in sim even
with the position override, since the physics step itself decides how a
follower's rotor moves relative to the leader (see `handMoveCheck` above) -
sim always assumes "aligned" for whatever list is passed.

## Safety notes

- `AUTOTUNER_TUNING_MODE` in `Constants.java` gates everything, including
  registering a new mechanism at all.
- Honor `voltLimit` and `estop` unconditionally, before anything else.
- Default `controlMode` to `Disabled` on every registration — don't persist
  a previous test's command.
- The bridge refuses to command anything unless the robot is enabled in
  **Teleop** (not Test — see `Autotuner/README.md`'s "Known limitation"
  section for why Test mode is specifically avoided).
- On real hardware, `handMoveCheck`/`addFollower`/`setZeroOffset`/`markLimit`
  never take a measurement from "commanded neutral while enabled" - they
  require a genuine enabled->disabled->enabled transition first. The bridge
  never disables or re-enables the robot itself; the dashboard only ever
  instructs the human to do it.
- Critically, *submitting* one of those four requests never requires the
  robot enabled - the bridge accepts them regardless of enable state (see
  `handleHandMoveRequest()`, dispatched before the enabled-only gate in
  `periodic()`). The human should never be told, or need, to enable the
  robot just to start a sequence whose entire point is touching the
  mechanism safely disabled - enabling it for that would be the opposite of
  safe. Submitting the request while already disabled works immediately.
- `voltageStep`, `findStaticOrGravityFF`, `motionMagicStep`, and `autoTuneKP`
  all refuse to drive the mechanism at or past a marked soft limit - checked
  every tick (and upfront, for the two closed-loop kinds, against the
  requested target) regardless of voltage limit or search state.
- The dashboard only asks the human to say "Enabling"/"Clear" and enable the
  robot for actions that actually need it enabled to do anything - the three
  voltage-driven searches. Registering a mechanism does *not* need this
  (just `AUTOTUNER_TUNING_MODE`). The dashboard determines whether the robot
  is actually enabled from `/Autotuner/robotEnabled` directly, never from a
  self-reported checkbox.
