# Autotuner Process — read this before tuning anything

This is the authoritative, ordered procedure for tuning a single mechanism
(elevator, pivot, or roller) using Phoenix Tuner + this dashboard. It exists
so an AI assistant guiding a human through tuning never has to guess what
step comes next, never skips a check, and never trusts a number it hasn't
verified.

**How the dashboard is meant to be used:** steps unlock one at a time — you
can't jump ahead to step 5 before step 4's check has passed. For most steps
the person at the robot clicks one "Run" button; the dashboard/robot bridge
executes the test, measures the result, and does the arithmetic (gear-ratio
cross-check, the kS/kG search, kV/kA from measured velocity/acceleration, the
kP search) itself. The only things left for a human to do are things that
genuinely require eyes on the physical mechanism (did it move the direction
it looked like it should, are the soft limits actually inside the true
extremes) — and even those are framed as a single yes/no double-check against
what the sensors already reported, never as re-entering a number.

**Rules for an AI assistant following this document:**

- Do the steps **in order**. Do not skip ahead because a human says "it's
  probably fine" — assume the human is probably wrong about at least one
  number (gear ratio most of all) and verify it with a check before moving
  on.
- Every step that produces a number has a **Check** immediately after it.
  Do not proceed to the next step until the check passes. If a check fails,
  stay on that step and re-derive the number — don't paper over it by
  nudging the next constant instead.
- Never accept a gear ratio, motor ID, or CAN ID from memory or from a guess.
  Cross-reference it against Phoenix Tuner (what's actually on the CAN bus)
  and against the robot's own constants file (what the code thinks it is).
  If those two disagree, stop and flag it — don't average them or pick one
  arbitrarily.
- If a check fails twice in a row for the same reason, stop and say so
  explicitly rather than continuing to retry blindly — that's a sign the
  actual problem is upstream (wrong mechanism, wrong CAN ID, loose
  mechanical connection, etc.), not a tuning number.

---

## Glossary (explain these to the human before they enter them)

| Constant | Meaning |
|---|---|
| **Gear ratio** (sensor-to-mechanism ratio) | How many motor rotations correspond to one rotation/unit of the actual mechanism. If one motor rotation moves the mechanism *less* than one unit, the ratio is less than 1. Wrong gear ratio invalidates every other constant tuned after it. |
| **kS** | Static friction feedforward — the minimum voltage needed just to get the mechanism moving at all (overcoming friction), for mechanisms *not* significantly affected by gravity (rollers, horizontal travel). |
| **kG** | Gravity feedforward — the voltage needed to hold the mechanism stationary against gravity (elevators, pivots). Replaces kS's role for mechanisms gravity acts on. |
| **kV** | Velocity feedforward — volts needed per unit of velocity to sustain that speed. |
| **kA** | Acceleration feedforward — volts needed per unit of acceleration to produce that acceleration. |
| **kP** | Proportional gain — corrective voltage per unit of *position error*. Tuned last, kept small, increased until the mechanism is accurate without oscillating. |
| **Cruise velocity** | The target steady-state velocity Motion Magic drives toward. |
| **Acceleration** | How quickly Motion Magic ramps up to cruise velocity. `cruise velocity / acceleration` = seconds to reach max speed. |
| **Gravity type** | Whether gravity feedforward should scale with the cosine of the angle (`Arm_Cosine`, for pivots) or stay constant (`Elevator_Static`, for elevators). |

---

## Step 0 — Identify the correct mechanism

1. Blink the mechanism (jog it briefly) and visually/aurally confirm it's the
   one making the sound/motion you expect.
2. If the wrong mechanism responds, the CANcoder/CAN ID naming is wrong —
   fix the name in Phoenix Tuner (and flag the mismatch; don't silently
   rename and move on without telling the human).
3. **Check:** the CAN ID shown in Phoenix Tuner for this device matches the
   CAN ID in the robot's own constants file (e.g. `IntakePivotConstants.java`
   → `CAN.at(id, "name")`). If they don't match, stop here — fix the
   mismatch before doing anything else.

## Step 1 — Factory reset & safe limits

1. Factory reset the motor controller (skip only if you are intentionally
   re-tuning a subset of constants and know the rest are still valid).
2. Limit voltage output to **±5V** for now. Raise later only once directional
   and gear-ratio checks have passed.

## Step 2 — Configure feedback

- **Has a CANcoder:** set Feedback → Remote Sensor, enter the CANcoder ID
  (visible on the Phoenix Tuner main page). Find the sensor offset by moving
  the mechanism to its true zero position and recording the sensor's
  reported value there.
- **No CANcoder:** enter the gear ratio directly as the sensor-to-mechanism
  ratio.
- After setting either, move the mechanism to zero and power-cycle the
  controller.

## Step 3 — Verify the gear ratio (do not trust it)

1. **Ask the human for the gear ratio** and which motor/mechanism it applies
   to — do not assume you already know it.
2. **Cross-check it** against the robot's constants file for this mechanism
   (e.g. the `reduction` field in `*Config` records) and flag out loud if the
   human's number and the code's number disagree.
3. **Check (the dashboard's gear-ratio test):** move the mechanism a known
   distance `x` by hand, and confirm Phoenix Tuner's / the dashboard's graph
   also reports `x` (within tolerance). This is the actual proof the ratio is
   right — a confirmed CAD spec doesn't substitute for this.
   - Pass → continue.
   - Fail → the ratio is wrong. Recompute it from the actual measured
     motor-rotations-per-mechanism-unit and retest. Do not proceed until this
     passes.

## Step 4 — Zero and direction

1. Put the mechanism at its true zero position and confirm the
   dashboard/Tuner reads (approximately) zero there.
   - **Check:** reading at physical zero is within tolerance of 0. Fail →
     re-check the sensor offset from Step 2.
2. Apply a small positive voltage (within the ±5V limit) and confirm the
   mechanism moves **up/forward** and the graph also goes up.
   - Mechanism goes the wrong physical direction → invert the motor.
   - Mechanism direction is correct but the graph goes the wrong way (only
     possible with a CANcoder) → invert the CANcoder instead.
   - **Check:** after any inversion, repeat this test until mechanism motion
     and graph motion agree in sign.

## Step 5 — Soft limits

1. Set soft limits slightly inside the true mechanical extremes (measured by
   hand-moving the mechanism to each end).
   - **Check:** commanding motion toward either soft limit stops before the
     hard stop, with margin.

## Step 6 — Find kS or kG

Use **VoltageOut** control mode for this entire step.

- **Rollers / horizontal mechanisms → kS:** starting around 0.1V, increase in
  small steps and find the *lowest* voltage that makes the mechanism just
  start moving. Round to the nearest 0.02 and record as kS.
- **Pivots / elevators (gravity-affected) → kG:** starting around 0.5V,
  find the lowest voltage that holds the mechanism moving *up* for an
  elevator. For a pivot, find the highest voltage that can be applied
  *without* the mechanism rising above horizontal (zero) — i.e. the voltage
  that just barely balances gravity at that angle. Round to the nearest 0.02
  and record as kG.
- Both go in Slot 0. Set the correct `GravityTypeValue` (`Arm_Cosine` for
  pivots, `Elevator_Static` for elevators). Gravity offset itself doesn't
  matter here — ignore it.
- **Check:** at the recorded kS/kG voltage and nothing more, the mechanism
  should just barely move (kS) or just barely hold/not-exceed zero (kG) —
  not accelerate away. If it visibly accelerates, the value is too high;
  re-run the search.

## Step 7 — Find kV and kA

Stay in **VoltageOut**. Prefer kV/kA a little too large over too small
(unlike kP, where too large causes oscillation).

1. Set up the dashboard to plot position, velocity, acceleration, and
   voltage together.
2. Start the mechanism below/behind the target so it's at speed by
   θ (pivot angle) ≈ 0°, or position ≈ 0 for a linear mechanism.
3. Run the mechanism at `Vo = 3 + kG` (or `3 + kS` for non-gravity
   mechanisms) volts for as long as safely possible without hitting anything.
4. Record `V` = max velocity reached and `A` = max acceleration reached (or,
   if there's no clean acceleration phase, take the steepest two adjacent
   velocity samples — since samples are ~20ms apart, multiply their
   difference by 50 to get units/sec²).
5. Compute:
   - Elevator: `kV = (Vo - kG) / V`, `kA = (Vo - kG) / A`
   - Pivot (evaluate at θ = 0 so cos θ = 1): `kV = (Vo - kG·cos θ) / V`,
     `kA = (Vo - kG·cos θ) / A`
   - Roller/horizontal: `kV = (Vo - kS) / V`, `kA = (Vo - kS) / A`
6. **Check:** re-run the same voltage step and confirm the dashboard's
   predicted velocity/acceleration (using the new kV/kA) tracks the actual
   measured curve reasonably closely. Large mismatch → redo the measurement,
   don't just nudge the number.

## Step 8 — Motion Magic cruise velocity / acceleration

1. Set cruise velocity = desired steady travel speed (units/sec).
2. Set acceleration such that `cruise velocity / acceleration` gives a
   sensible time-to-max-speed for this mechanism.
3. **Check:** no check yet needed — this is validated together with kP in
   Step 10.

## Step 9 — kP

1. Start small (e.g. 0.02) in Slot 0.
2. Increase by roughly 2x at a time only if there's visible steady-state
   position error during the Step 10 test.
3. **Check:** stop increasing the moment the mechanism starts to shake/
   oscillate at the target — back off to the last stable value.

## Step 10 — Test the full config

1. Switch the control mode to **MotionMagicVelocity** (not VoltageOut).
2. Pick a small target position first, in case something is still wrong.
   Keep a hand ready to disable.
3. **Checks, in order of what to fix if something's off:**
   - Too slow to reach target → raise cruise velocity/acceleration (Step 8),
     retest.
   - Reaches target but inaccurate (steady-state error) → raise kP (Step 9),
     retest. Expect to adjust kP multiple times.
   - Oscillates around target → kP is too high, back off.
   - Jumps/overshoots unpredictably → kV/kA are wrong — redo Step 7. Even a
     0.1 change in kV/kA can matter a lot.
   - Struggles to ever reach the target → re-check the CANcoder offset
     (Step 2) before touching any gain.

## Step 11 — Generate the final constants

1. Locate the mechanism's existing `*Constants.java` file and its
   `PIDGains` / `MotionMagicConfig` records.
2. Diff the newly tuned values against whatever is currently checked in
   under `case COMP ->` (not `case SIM ->` — leave sim values alone).
3. Output the new values in the exact literal format already used in that
   file (e.g. `new PIDGains(kP, kI, kD, kS, kV, kA, kG)`,
   `new MotionMagicConfig(acceleration, cruiseVelocity)`), ready to paste
   directly into `case COMP ->`.
4. Do **not** edit the constants file yourself — hand the human the
   copy-pasteable snippet and let them (or a follow-up request with explicit
   permission) apply it, since that file lives outside `Autotuner/`.

## If something can't be resolved

- Can't identify the problem → say so and suggest asking another programmer,
  don't guess indefinitely.
- Suspect it isn't a software/tuning problem (mechanical slop, wiring,
  CAN bus issue) → say so explicitly rather than continuing to chase gains
  that will never converge.
