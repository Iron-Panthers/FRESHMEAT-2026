# Autotuner

A locally-hosted tuning dashboard, in the same family as PhotonVision / Limelight /
the sim GUI: a web page you open in a browser that talks directly to
NetworkTables, so you can tune a mechanism's PID/feedforward constants without
needing WiFi (sim, USB, Ethernet, or WiFi to the roboRIO all work the same way).

**Scope boundary:** everything in this `Autotuner/` folder is fair game to edit
freely. Anything outside it requires explicit go-ahead first. You've given
that go-ahead once already (the robot-side bridge + roboRIO hosting below) —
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
- **`webapp/`** — the dashboard itself. Plain HTML/CSS/JS, no build step, no
  npm, nothing to compile — so it can be copied straight onto the roboRIO (or
  anywhere) and opened in a browser. Talks to NetworkTables over the NT4
  WebSocket protocol directly (same port WPILib's own tools use: 5810).
- **`server/AutotunerServer.java`** — a ~100-line, zero-dependency static file
  server (uses only `com.sun.net.httpserver` from the JDK, no vendordeps) that
  serves `webapp/`. Useful for testing the dashboard against sim without
  deploying anything to a robot.

## Now wired into the robot (outside this folder — built with your go-ahead)

- `src/main/java/frc/robot/subsystems/autotuner_bridge/AutotunerBridge.java` —
  the robot-side half. Publishes live telemetry and executes the scripted
  checks (`gearRatioCheck`, `voltageStep`, `motionMagicStep`) for whichever
  mechanisms are listed in `AutotunerBridgeConstants.REGISTERED_MECHANISMS`.
  **Does nothing until you edit that file**: add a `MechanismRegistration`
  for the motor you're tuning and flip `ENABLED` to `true`. It only ever acts
  while the robot is in **Test mode**, and goes neutral instantly if
  `ENABLED` is false, the dashboard's E-STOP is set, or Test mode ends.
  See the big warning in that file about not registering a CAN ID that a
  real subsystem in `RobotContainer` is also driving — one motor, one
  controller, at a time.
- `src/main/java/frc/robot/subsystems/autotuner_bridge/AutotunerWebServer.java` —
  hosts `webapp/` from the robot itself on port `5802`, the same way
  PhotonVision hosts its own page. Also gated on `ENABLED`; costs nothing
  when off.
- `build.gradle` — added an `autotunerWebappDeploy` artifact so `webapp/`'s
  files land on the roboRIO at `/home/lvuser/deploy/autotuner-webapp` on
  every deploy. `Autotuner/webapp/` stays the single source of truth; nothing
  is duplicated by hand.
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
java -cp Autotuner/server/out AutotunerServer Autotuner/webapp 8080
```
Open `http://localhost:8080`. You can click through all 12 steps; telemetry
stays at `—` and the "no robot-side bridge detected" hint stays visible,
since nothing is connected yet.

**3. Dashboard talking to a real NetworkTables server, bridge not enabled
yet** — confirms the NT4 WebSocket connection itself:
```
./gradlew simulateJava
```
With sim running (it starts an NT4 server on `localhost:5810`), connect the
dashboard to `localhost:5810`. Connection status should flip to
"connected". Telemetry still stays blank — `AutotunerBridgeConstants.ENABLED`
defaults to `false` and `REGISTERED_MECHANISMS` is empty, so there's nothing
publishing yet. This step proves the transport works end-to-end without
touching any real motor.

**4. Full loop, against one real mechanism:**
   1. In `AutotunerBridgeConstants.java`, add one `MechanismRegistration` for
      the mechanism you're about to tune (CAN ID + bus, CANcoder if any) and
      set `ENABLED = true`.
   2. Make sure that mechanism's real subsystem is **not** also constructed
      in `RobotContainer`'s `case COMP ->`/`case SIM ->` blocks for whatever
      robot type you're deploying to — comment it out if it is, same pattern
      already used there for not-yet-wired-up mechanisms.
   3. Deploy (real robot) or run sim.
   4. Open the dashboard — either `http://<robot host>:5802` (hosted by
      `AutotunerWebServer`) or the standalone `AutotunerServer` from step 2 —
      and connect it to that robot's NT4 address (`localhost:5810` for sim,
      `roborio-<TEAM>-frc.local:5810` or the robot's static IP for a real
      bot, same port over USB/Ethernet/WiFi).
   5. Enter the mechanism's key (matching exactly what you put in
      `AutotunerBridgeConstants`) in the dashboard's "Mechanism" card.
   6. Put the robot in **Test mode** (required — the bridge refuses to
      command anything outside Test mode) and work through `PROCESS.md`
      step by step. Telemetry should now show live numbers, and the
      "Run check" buttons should return real pass/fail results instead of
      doing nothing.
   7. Hit the dashboard's E-STOP checkbox at any point and confirm the
      mechanism goes neutral immediately, regardless of what step you're on.

Steps 1–3 need no mechanical access and are safe to do right now to validate
the plumbing. Step 4 is the real test and should be done with the usual FRC
safety practices (hands near disable, mechanism clear to move, low voltage
limits first) exactly as `PROCESS.md` describes.
