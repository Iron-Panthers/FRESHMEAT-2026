# Autotuner

A locally-hosted tuning dashboard, in the same family as PhotonVision / Limelight /
the sim GUI: a web page you open in a browser that talks directly to
NetworkTables, so you can tune a mechanism's PID/feedforward constants without
needing WiFi (sim, USB, Ethernet, or WiFi to the roboRIO all work the same way).

**Scope boundary:** everything in this `Autotuner/` folder, plus the
dashboard's actual files at `src/main/deploy/autotuner-webapp/` (moved there
so the same standard GradleRIO deploy mechanism ships it to the roboRIO - see
"Now wired into the robot" below), is fair game to edit freely. Anything else
outside this folder requires explicit go-ahead first. You've given that
go-ahead once already (the robot-side bridge + roboRIO hosting below) —
further changes outside this folder still get flagged before I make them.

## Why this exists

Tuning FRC mechanisms (elevators, pivots, rollers) is a precise, order-dependent
process (gear ratio → direction → soft limits → kS/kG → kV/kA → kP → Motion
Magic cruise/accel). It's easy for a human *or* an AI assistant walking someone
through it to skip a check, mix up units, or trust a wrong gear ratio and have
every downstream number be garbage. `PROCESS.md` turns the tuning procedure
into an explicit checklist with a pass/fail check after every single step, so
nobody — human or AI — has to guess what "next" means.

## Pieces

- **`PROCESS.md`** — the step-by-step tuning procedure + a glossary of every
  constant (kS, kG, kV, kA, kP, cruise velocity, acceleration). Read this
  first. This is what an AI assistant (e.g. Claude) should follow verbatim
  when walking a human through tuning a mechanism.
- **`NT_SCHEMA.md`** — the NetworkTables topic contract between the webapp and
  the robot. Defines exactly what topics the dashboard reads/writes.
- **`src/main/deploy/autotuner-webapp/`** — the dashboard itself (lives
  outside this folder, see "Scope boundary" above). Plain HTML/CSS/JS, no
  build step, no npm, nothing to compile. Talks to NetworkTables over the
  NT4 WebSocket protocol directly (same port WPILib's own tools use: 5810).
  Living under `src/main/deploy/` means the project's existing, standard
  `frcStaticFileDeploy` artifact ships it to the roboRIO automatically on
  every deploy, and `Filesystem.getDeployDirectory()` finds it correctly in
  both simulation and on real hardware with no special-casing.
- **`server/AutotunerServer.java`** — a ~100-line, zero-dependency static file
  server (uses only `com.sun.net.httpserver` from the JDK, no vendordeps)
  that serves any directory you point it at. Useful for testing the
  dashboard's UI with no robot running at all.

## Now wired into the robot (outside this folder — built with your go-ahead)

- `src/main/java/frc/robot/subsystems/autotuner_bridge/AutotunerBridge.java` —
  the robot-side half. Knows nothing about any specific mechanism at compile
  time: the dashboard sends a *minimal* one-time `setupRequest` (just CAN ID
  + bus + gravity type) for a mechanism key it makes up itself, and the
  bridge discovers that on NetworkTables, factory-resets and builds the
  TalonFX handle on the spot. Gear ratio, followers, a CANcoder, zero,
  soft limits, and neutral mode are all added incrementally afterward
  through their own requests — nothing requires re-registering.
  **Design rule:** the robot does everything it can do itself (factory
  reset, current limits, feedback config, kS/kG, kV/kA, kP); a human is
  only ever asked for a genuine design choice (gear ratio, gravity type,
  cruise velocity, coast/brake) or to physically move the mechanism by
  hand — nothing applies test voltage to find a direction, a follower's
  alignment, or a soft limit, since moving it by hand is safer and easier.
  See `NT_SCHEMA.md` for the full topic/test-kind contract.
  **The only thing that still lives in code** is the global
  `Constants.AUTOTUNER_TUNING_MODE` safety switch — flip it to `true` for a
  deliberate tuning session. It only ever acts while the robot is enabled in
  **Teleop** (not Test — Test mode has a confirmed CAN-communication bug for
  dynamically-constructed devices in this project's sim; see "Known
  limitation" below), and goes neutral instantly if the switch is false, the
  dashboard's E-STOP is set, or the robot leaves Teleop/becomes disabled. In
  simulation, each registered mechanism also gets a generic physics model (flywheel/arm/
  elevator, picked by gravity type) so the voltage-driven checks (kS/kG,
  kV/kA, kP) still have real motion to measure, and the hand-move-based
  checks are bypassed automatically since there's nothing physical to hold.
  See the big warning in that file about not registering a CAN ID that a
  real subsystem in `RobotContainer` is also driving — one motor, one
  controller, at a time.
- `src/main/java/frc/robot/subsystems/autotuner_bridge/AutotunerWebServer.java` —
  hosts `src/main/deploy/autotuner-webapp/` from the robot itself on port
  `5802`, the same way PhotonVision hosts its own page. Also gated on
  `Constants.AUTOTUNER_TUNING_MODE` — doesn't even start the server when
  off. Reads via `Filesystem.getDeployDirectory().resolve("autotuner-webapp")`
  — one line, no branching, since that call already resolves correctly in
  both simulation and on real hardware once the files live under the
  standard `src/main/deploy/` directory.
- `build.gradle` — no Autotuner-specific artifact needed; the project's
  existing `frcStaticFileDeploy` artifact already mirrors all of
  `src/main/deploy/` (which now includes `autotuner-webapp/`) to the
  roboRIO on every deploy.
- `RobotContainer.java` — two added lines: constructs `AutotunerBridge` (a
  normal `SubsystemBase`, so `CommandScheduler` calls its `periodic()`
  automatically) and starts `AutotunerWebServer`.

## How to test

**1. Compile check (no hardware, no deploy):**
```
./gradlew compileJava
```
This alone catches any syntax/type errors in the new Java files.

**2. Dashboard UI, with no robot at all** — just confirms the page, NT4
client, and wizard navigation work:
```
javac Autotuner/server/AutotunerServer.java -d Autotuner/server/out
java -cp Autotuner/server/out AutotunerServer src/main/deploy/autotuner-webapp 5800
```
Open `http://localhost:5800`. Steps unlock one at a time as their checks
pass, so with nothing connected you'll only see step 0; telemetry stays at
`—` and the "no robot-side bridge detected" hint stays visible.

**3. Dashboard talking to a real NetworkTables server, bridge not enabled
yet** — confirms the NT4 WebSocket connection itself:
```
./gradlew simulateJava
```
With sim running (it starts an NT4 server on `localhost:5810`), connect the
dashboard to `localhost:5810`. Connection status should flip to
"connected". Telemetry still stays blank — `Constants.AUTOTUNER_TUNING_MODE`
defaults to `false`, so there's nothing publishing yet. This step proves the
transport works end-to-end without touching any real motor.

**4. Full loop, against a mechanism (real or simulated):**
   1. In `Constants.java`, set `AUTOTUNER_TUNING_MODE = true`. Nothing else
      in code — no mechanism list to edit.
   2. If testing against a real mechanism, make sure its real subsystem is
      **not** also constructed in `RobotContainer`'s `case COMP ->` block —
      comment it out if it is, same pattern already used there for
      not-yet-wired-up mechanisms. (Not needed for a from-scratch sim test.)
   3. Deploy (real robot) or run `./gradlew simulateJava`.
   4. Open the dashboard — either `http://<robot host>:5802` (hosted by
      `AutotunerWebServer`, confirmed working against `simulateJava`) or the
      standalone `AutotunerServer` from step 2 —
      and connect it to that robot's NT4 address (`localhost:5810` for sim,
      `roborio-<TEAM>-frc.local:5810` or the robot's static IP for a real
      bot, same port over USB/Ethernet/WiFi).
   5. Enable the robot in **Teleop** (required — not Test; see "Known
      limitation" below).
   6. Fill out Step 0 in the dashboard (key, CAN ID/bus, gravity type) and
      click Connect — this is what actually creates the hardware handle on
      the robot, live, no redeploy needed. Gear ratio, followers, a
      CANcoder, zero, soft limits, and neutral mode each get their own step
      afterward.
   7. Work through the rest of `PROCESS.md` step by step. Telemetry should
      show live numbers, and "Run" buttons should return real pass/fail
      results instead of doing nothing.
   8. Hit the dashboard's E-STOP checkbox at any point and confirm the
      mechanism goes neutral immediately, regardless of what step you're on.

Steps 1–3 need no mechanical access and are safe to do right now to validate
the plumbing. Step 4 against a real mechanism should be done with the usual
FRC safety practices (hands near disable, mechanism clear to move, low
voltage limits first) exactly as `PROCESS.md` describes — against sim, there's
no mechanical risk at all, which is why that's the recommended way to dry-run
a new registration before ever pointing it at a real motor.

## Safety: hand-move checks require a genuine disable, and automated search never approaches a soft limit

Two safety-driven changes on top of everything above:

- **Hand-move interactions (`handMoveCheck` - which also resolves any
  queued followers' alignment - `setZeroOffset`, `markLimit`) require the
  robot to actually go disabled before they'll take a measurement** - not
  just "commanded neutral while still enabled," and this holds in sim too,
  not just on real hardware, now that a "Sim position" override box stands
  in for the human's hands there. Sending one of these requests makes the
  bridge respond immediately with `"pending": true` and a plain "disable
  the robot now" instruction - deliberately *not* yet telling the human to
  touch the mechanism, and deliberately *not* requiring the robot already
  be enabled to submit the request in the first place (disabled is the
  expected, safe starting state). Only once the bridge has actually seen
  the robot go disabled does it send a second `pending` update with what to
  physically do (move it, hold it at zero, hold it at a limit) and the
  reminder to say "Enabling", wait for "Clear", and re-enable to finish. The
  bridge watches for that real enabled→disabled→enabled transition
  (`AutotunerBridge.PendingHandMove`/`finalizePendingHandMove()`) before it
  will finalize a pass/fail result - it never flips the enable state itself.
  `app.js` shows whichever pending message is current inline and waits for
  the real result. Follower alignment specifically still can't be measured
  for real in sim (the physics only moves a follower's rotor the way the
  dashboard's own code already assumes), so sim always reports a follower
  as aligned regardless of the override box.
- **The automated searches (`findStaticOrGravityFF`/kS-kG, the kV/kA step
  response, `autoTuneKP`'s ladder search) now refuse to move past a marked
  soft limit, period.** Each one checks the mechanism's cached soft-limit
  state (`atOrPastSoftLimit()`) before every step and aborts immediately
  with a clear message if it would cross a marked limit; `motionMagicStep`
  and `autoTuneKP` also reject a requested target upfront if it's already at
  or beyond a marked limit, before ever commanding voltage. This only
  applies once a limit has actually been marked via `markLimit` - mark both
  directions as part of the normal `PROCESS.md` flow before running any
  automated search.
- **The dashboard asks for the verbal "Enabling"/"Clear" safety call-out only
  for the specific actions that actually need the robot enabled to do
  anything** - registering a mechanism (Step 0) and the three voltage-driven
  searches (kS/kG, kV/kA, auto kP). It's shown inline in that step's own
  question area (not a persistent banner), and there's nothing to check -
  the robot's own `/Autotuner/robotEnabled` telemetry (published every tick,
  global, not per-mechanism) tells the dashboard directly whether it's
  actually enabled, and the action continues automatically the moment it is.
  Everything else (config-only requests, and the hand-move checks' own
  disable-first flow above) never shows this prompt at all.

## Sim motion — fixed

Dynamic registration, the hand-move-bypass logic, `setZeroOffset`,
`setNeutralMode`, `markLimit`, and now the voltage-driven checks
(`voltageStep`, `findStaticOrGravityFF`) are all confirmed working against a
live sim session, with real, physically plausible motion (voltage scales
linearly with measured velocity, as expected for a DC motor).

Two real, separate causes were found and fixed:

1. **Test mode has a genuine CAN-communication bug** for a dynamically-constructed
   device in this project's sim — a minimal proof of concept (a bare
   `TalonFX`, dynamically constructed, driven with a raw `VoltageOut`, zero
   Autotuner code involved) showed repeated `Could not transmit CAN Frame` /
   `CAN frame not received/too-stale` / `Device firmware could not be
   retrieved` errors tied directly to that device's ID in Test mode, and zero
   such errors for the identical construction in Teleop. The Autotuner now
   requires **Teleop** (enabled), not Test (see `Constants.AUTOTUNER_TUNING_MODE`).
2. **`TalonFXSimState.getMotorVoltage()` isn't trustworthy for a
   dynamically-registered device's physics step, even with clean CAN
   communication in Teleop.** This turned out to match the *dominant* pattern
   already used elsewhere in this codebase: `GenericRollersIOSim` never reads
   it back either (`followsTalonClosedLoop()` defaults to `false` and is
   never overridden anywhere) — it tracks the voltage it commanded in Java
   and feeds that straight into its own WPILib physics model.
   `GenericSuperstructureIOSim` (`IntakePivot`) is the one exception that
   reads it back unconditionally, and matching that exactly (construction
   timing, config shape, Teleop mode) still didn't produce motion. Switching
   to the dominant pattern - track the commanded voltage for open-loop
   `voltageStep`/`findStaticOrGravityFF` instead of reading it back - fixed
   it immediately.

**`motionMagicStep` and `autoTuneKP` are now fixed too** - same idea as the
open-loop fix above, generalized: a Java-side trapezoidal profile
(`edu.wpi.first.math.trajectory.TrapezoidProfile`, same one WPILib's own
profiled-PID patterns use) generates a position/velocity reference each
tick, driven by a feedforward (kS or kG, kV, kA) + P/D correction, instead
of trusting CTRE's internal Motion Magic voltage in sim. Confirmed directly:
a mechanism commanded to a fresh target with reasonable gains (e.g. kP≈0.64
for this project's placeholder arm physics) reaches it to within ~0.005-0.02
rotations - comfortably inside the pass tolerance - over several direct
`motionMagicStep` calls.

**One more real bug found and fixed along the way:** `AutotunerBridge.periodic()`
called `applyLiveConfigIfChanged()` *before* checking whether a test was
active. `autoTuneKP` manages Slot0's kP itself as it searches (via its own
`applyKP()`), but the dashboard's `gains` NT topic still held whatever kP it
had *before* the search started - the UI only writes the final kP back
after the test finishes. Every tick during the search, `applyLiveConfigIfChanged()`
would see that stale topic value, decide it differed from what the search
had just set, and silently stomp it back - meaning the search was unknowingly
fighting itself the entire time it ran, regardless of which kP it thought it
was testing. This was latent in the design before today (the old
`getMotorVoltage()`-based sim path never depended on the tracked kP value at
all, so the stomping had no effect), and became directly consequential only
once sim physics started depending on it correctly. Fixed by checking
`activeTest != null` before `applyLiveConfigIfChanged()`, so an active
test's own gain management always wins; `app.js`'s Step 10 now also calls
`sendGains()` once the search completes, so the dashboard's own NT state
reflects the final kP afterward.

**Known follow-up, not a regression:** the `autoTuneKP` ladder search's own
heuristics (oscillation detection via sign-change counting, no `kD` search)
can behave oddly against this new Java-side controller's specific dynamics
for some mechanisms - e.g. detecting "oscillating" on the very first
(smallest) trial for one placeholder-physics test case, when the underlying
motion is actually just an underdamped response to feedforward, not
kP-driven instability. The underlying motion/voltage pipeline this depends
on is confirmed correct (see the direct `motionMagicStep` convergence
above); refining the search heuristic itself (e.g. adding a `kD` search, or
checking "settled for N consecutive ticks" instead of "within tolerance at
this exact instant") is a narrower, separate improvement if needed later.

The root cause of why `getMotorVoltage()` specifically doesn't work for a
dynamically-registered device was never isolated beyond this - the actual
logic that turns a `setControl()` request into that physics number lives in
CTRE's closed-source native layer (confirmed by reading the real Phoenix6
Java sources jar - every sim/config call bottoms out in native JNI calls
keyed purely by device ID). It no longer matters for this tool's correctness
since the open-loop tests now track their own commanded voltage instead.
