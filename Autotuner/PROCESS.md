# Autotuner Process — read this before tuning anything

This is the authoritative, ordered procedure for tuning a single mechanism
(elevator, pivot, or roller) using this dashboard. It exists so an AI
assistant guiding a human through tuning never has to guess what step comes
next, never skips a check, and never trusts a number it hasn't verified.

**Nothing here requires touching code.** You register a mechanism by typing
its CAN ID and bus straight into the dashboard — `AutotunerBridge` builds the
hardware handle (with a factory reset) on the spot; this works whether or
not the robot is enabled. The only code that exists for this tool is the
global `AUTOTUNER_TUNING_MODE` safety switch in `Constants.java`, which
someone flips on once per deliberate tuning session — and the robot must be
enabled in **Teleop** (not Test — see `Autotuner/README.md`'s "Known
limitation" section for why) whenever a step actually needs it.

**Guiding principle: the robot does what it can, the human does what only a
human can.** Every constant the robot can measure or configure itself, it
does — factory reset, current limits, feedback config, neutral mode,
kS/kG/kV/kA, kP. A human is only ever asked for two kinds of things:
1. A genuine **design choice** no amount of code can know (gear ratio,
   gravity type, cruise velocity, coast vs. brake).
2. To **physically move the mechanism by hand.** Applying test voltage to
   figure out a direction, a follower's alignment, or a soft limit is
   avoidable risk for no good reason — a human moving the mechanism by hand
   is both safer and easier, so every one of those checks works that way
   instead of by commanding voltage.

**Running this in simulation:** there's no physical mechanism to hold or
move by hand, so Step 1/3/4 use the dashboard's "Sim position" override
box (sidebar) to stand in for the human's hands — the measurement itself is
real, not assumed, and still goes through the same disable/re-enable cycle.
The one exception is follower alignment (also part of Step 1): the
simulated physics only moves a follower's rotor the way the dashboard's own
code already assumes, so there's nothing independent to measure there —
sim always reports a follower as aligned. Checks that genuinely measure
something by voltage (kS/kG search, kV/kA, kP) run for real in both sim and
on real hardware, against a generic simulated physics model chosen by
gravity type.

**Safety requirements:**
- Registering a mechanism (Step 0), and every hand-move step (gear
  ratio/direction/followers, zero, soft limits) **never** require the robot
  enabled to even start — on the contrary, starting a hand-move step while
  disabled (the normal, safe state) is exactly what lets it proceed straight
  to telling you what to physically do. The dashboard will never tell you to
  enable the robot just so you can touch the mechanism; doing that would be
  the opposite of safe.
- The dashboard only ever asks you to enable the robot for the three
  automatic voltage-driven searches (Steps 6, 7, 9). When one of those
  needs it, that step's own question area shows a reminder to say
  "Enabling" out loud, wait for "Clear" from someone else, then flip the
  robot to enabled — it continues automatically the moment the robot
  actually reports enabled, with nothing to check or click.
- Every hand-move step requires the robot to be genuinely **disabled**, not
  just neutral while enabled, before it's willing to take the measurement.
  If the robot happens to be enabled when you start one of these, the
  dashboard first tells you to disable it; only once it has actually seen
  that happen does it tell you what to physically do (move the mechanism,
  hold it at zero, hold it at a limit) and to say "Enabling", wait for
  "Clear", then re-enable to finish. It never disables or enables the robot
  itself, and it will not take the measurement until it has actually seen
  you disable and re-enable in that order.
- The automated kS/kG search, the kV/kA step response, and the kP search
  will refuse to drive the mechanism past a soft limit you've marked (Step
  4) — mark both directions before running any of those.

**Rules for an AI assistant following this document:**

- Do the steps **in order**. Do not skip ahead because a human says "it's
  probably fine" — assume the human is probably wrong about at least one
  number (gear ratio most of all) and verify it with a check before moving
  on.
- Every step that produces a number has a **Check** immediately after it.
  Do not proceed to the next step until the check passes.
- Never accept a gear ratio, motor ID, or CAN ID from memory or from a guess
  — only from what the human reads directly off Phoenix Tuner / the physical
  robot, and only trust it once the dashboard's own hand-move check confirms
  it independently.
- If a check fails twice in a row for the same reason, stop and say so
  explicitly rather than continuing to retry blindly.
- Redoing an already-passed step (going back and re-running it with a new
  value) invalidates every step after it — the dashboard locks them again
  automatically, since whatever they measured may no longer hold.

---

## Glossary

| Constant | Meaning |
|---|---|
| **Gear ratio** (sensor-to-mechanism ratio) | How many motor rotations correspond to one rotation/unit of the actual mechanism. Wrong gear ratio invalidates every other constant tuned after it. |
| **kS** | Static friction feedforward — minimum voltage needed just to get a non-gravity mechanism (roller, horizontal travel) moving at all. |
| **kG** | Gravity feedforward — voltage needed to hold a gravity-affected mechanism (elevator, pivot) stationary. |
| **kV** | Velocity feedforward — volts per unit of velocity to sustain that speed. |
| **kA** | Acceleration feedforward — volts per unit of acceleration to produce it. |
| **kP** | Proportional gain — corrective voltage per unit of position error. Tuned last, kept small. |
| **Cruise velocity / acceleration** | Motion Magic's target steady speed and how fast it ramps there — a design choice, not a measurement. |
| **Gravity type** | `Arm_Cosine` (pivot, gravity scales with angle), `Elevator_Static` (elevator, constant), or `none` (roller/horizontal). |
| **Neutral mode** | What the motor does with no command: `Coast` (spins freely) or `Brake` (resists). Coast usually suits rollers/intakes; Brake usually suits anything that should hold position (arms, elevators). |
| **Follower** | An extra motor mirroring the leader's output — some mechanisms are driven by two or more ganged motors. |

---

## Step 0 — Register the leader motor

Enter the CAN ID and bus shown in Phoenix Tuner (not from memory), and the
gravity type. Click Register — the bridge factory-resets the controller and
builds the hardware handle automatically; nothing to do in Tuner first, and
the robot does not need to be enabled for this.

**Check:** dashboard reports `connected`. If not, the CAN ID/bus is wrong —
fix and retry.

## Step 1 — Gear ratio, direction & followers, in one hand-move

Enter the gear ratio and a distance, and optionally queue any follower
motors' CAN IDs — they all get resolved from the SAME physical move, no
need to repeat it per follower. Click to grab the starting position; on
real hardware you're then told to disable the robot, move the mechanism
that far in whatever direction you want to call "forward" (in sim, use the
"Sim position" box instead), then re-enable. One action proves the gear
ratio, establishes the direction convention, AND determines every queued
follower's alignment at once.

**Check:** dashboard reports pass/fail automatically.
- Magnitude and sign both match → done. Any followers are shown as a tile
  (`#36 aligned`) and wired up with the correct `Follower` control
  automatically, regardless of whether the gear ratio itself passed.
- Magnitude matches, sign doesn't → the bridge inverts the motor
  automatically and says so; move it the same way again to confirm.
- Magnitude doesn't match → the gear ratio is wrong; re-enter and retry.
- **In simulation:** the measurement is real (via the Sim position box),
  except follower alignment specifically, which is always reported aligned
  — see "Running this in simulation" above for why.

## Step 2 — CANcoder (if any)

Add it if present (assumed mounted 1:1 on the mechanism), or skip.

## Step 3 — Set zero

Hold the mechanism at its true zero position (or set the Sim position box
to 0) and confirm — this makes "here" read as 0 (sets the CANcoder's magnet
offset if there's a CANcoder, or zeroes the internal sensor otherwise). Do
this **before** marking soft limits in the next step, since limit positions
are meaningless without a correct zero first.

## Step 4 — Soft limits (skip for rollers)

Rollers and continuously-spinning mechanisms have no travel limits — skip
this step entirely for those (and if a limit was marked by mistake before
realizing that, skipping clears it automatically). For anything else: hold
the mechanism at one physical extreme and mark it, then the other extreme
and mark it. No voltage applied for this either — the dashboard just reads
the position you're holding it at and records it with a safety margin
automatically, and displays the recorded value. A "Clear" button appears
next to each marked limit in case it was set wrong.

## Step 5 — Neutral mode

Pick Coast or Brake. Rollers are normally Coast, and things that should
hold their position are normally Brake — but either is a real, selectable
choice.

## Step 6 — Find kS or kG (automatic)

This one *is* voltage-driven, because it's measuring a threshold, not a
direction — nothing for a human to do except watch, except on a pivot
(`Arm_Cosine`), where you prop the arm up at position zero using something
fixed first — never hold it by hand, since it can move suddenly once it
overcomes gravity. The dashboard ramps voltage up on its own and stops the
instant the mechanism moves at all, reporting that voltage as kS (no
gravity) or kG (gravity-affected), rounded to 0.02 — only the slightest
motion is needed, not a full traversal.

## Step 7 — Find kV and kA (automatic)

The dashboard computes the run voltage itself (`Vo = 3 + kG` or `3 + kS`),
runs it briefly, and computes kV/kA from the measured motion. No manual
voltage entry, no manual arithmetic.

## Step 8 — Motion Magic cruise velocity / acceleration

A design choice — how fast you actually want this mechanism to travel.
Pre-filled with a conservative default derived from Step 7's measurement;
override it if you want something different.

## Step 9 — Auto-tune kP

The dashboard runs a bounded search by itself: starts small, doubles kP on
steady-state error, halves it and stops the instant it detects oscillation.
Reports one of:
- `converged` → done.
- `oscillating` → backed off automatically; done.
- `inaccurate` (steady-state error, no oscillation, ran out of trials) →
  kV/kA are probably off — redo Step 7.
- `tooSlowOrStuck` (never got close) → re-check the zero/offset (Step 3) or
  the Motion Magic config (Step 8) before touching gains further.

## Step 10 — Generate the final constants

Locate the mechanism's existing `*Constants.java` file — the **only** step
where existing code matters at all, and only as the destination for the
result. Diff the newly tuned values against `case COMP ->` (leave `case SIM
->` alone), and paste the dashboard's generated `PIDGains`/`MotionMagicConfig`
literal in directly. Don't edit the file from the dashboard itself — that
file lives outside `Autotuner/`.

## If something can't be resolved

- Can't identify the problem → say so and suggest asking another programmer.
- Suspect it isn't a software/tuning problem (mechanical slop, wiring, CAN
  bus issue) → say so explicitly rather than chasing gains that will never
  converge.
