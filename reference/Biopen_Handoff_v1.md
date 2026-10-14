# Biopen (Quixotix Dual Fluid Mixing System) — Handoff Notes

Summary of the flow-rate/ratio-consistency debugging session, for the rest of the team.

## What the system is

A 3D pen for biomedical applications that draws from two syringes of different
biomedical fluids and dispenses them in a user-set ratio. The firmware's welcome
screen names it "Quixotix Dual Fluid Mixing System."

**Electronics stack:**
- Arduino Uno
- SSD1306 OLED display (128×32), I2C on A4/A5
- Rotary encoder for menu input — CLK on D2, DT on D3, BTN on D4
- Two linear actuators driving the syringe plungers (Actuator A / Syringe A on D9, Actuator B / Syringe B on D10)
- A custom PCB (`Biopen.kicad_pcb`) — note: this file was imported from Gerbers and has no retained net/component names, so it can't be used to trace pin connectivity programmatically

## The actuators

Identified from the physical label as **Actuonix L12‑100‑210‑12‑I**:
- 100mm physical stroke, 210:1 gear ratio, 12V
- No-load top speed ≈ 6.5mm/s (lower under real fluid backpressure)
- The "‑I" suffix means it has an **integrated, non-programmable position controller** — it is not a bare DC motor. It handles its own closed-loop control and bidirectional drive internally; you only ever send it a target, never a direction.

**6 leads across 2 connectors**, only one of which is active at a time:

| Lead (color) | Function | Notes |
|---|---|---|
| Green | 4–20mA current input | Position command mode 1 |
| Blue | 0–5V analog **or** 1kHz PWM | Position command mode 2 — duty cycle % = stroke % |
| White | RC servo pulse input | Position command mode 3 — 1.0ms = retracted, 2.0ms = extended |
| Purple | 0–3.3V position feedback (output) | Not a command input — reports actual position |
| Red | Power (V+) | — |
| Black | Ground | — |

At power-up, the actuator scans Green/Blue/White for a valid signal and locks into whichever mode it sees first; the others are disabled until the next power cycle.

**Confirmed wiring** (from the team's hand-drawn PCB-to-actuator map):

| Actuator lead | PCB-side wire |
|---|---|
| Red (V+) | Red |
| Black (GND) | Orange |
| Blue (signal in) | Brown |
| Purple (feedback out) | Black |

White (RC) and Green (4–20mA) are **not connected**. This confirms the actuator is running in **0–5V/PWM position-command mode on the Blue lead**, which lines up with the firmware driving it via `analogWrite()` on D9/D10. It also confirms the Purple feedback line is physically wired back to the PCB, even though the original firmware never reads it.

## Issues reported

1. Flow rate wasn't constant across different mixing ratios, and was too fast for some ratios. Wanted flow rate to be settable from the menu.
2. Dispensing was inconsistent — stops/hesitation occurred when the lower-ratio syringe's actuator tried to match pace with the other actuator, so the delivered ratio didn't match what was set.

## Root cause

- The original `moveToTargets()` synced both actuators to finish together using a Bresenham-style integer accumulator (`totalSteps = max(deltaA, deltaB) * 3`). When one actuator needed a much smaller position delta than the other, its fractional accumulator only crossed an integer threshold — and therefore only sent the actuator a *new* position command — once every several loop iterations. In between, the commanded target didn't change, and since the actuator's internal controller settles and holds at whatever target it's last given, it would sit genuinely still for stretches. That's the literal mechanism behind the reported "stops."
- There was no actual speed/flow-rate control anywhere in the firmware. The real movement speed was just whatever the actuator's internal controller did while chasing a stream of rapidly-changing micro-targets — which is why flow rate varied and could run too fast for some ratios.
- Secondary bug: `STROKE_MM` was set to `180.0` in the original code, but the real hardware is a 100mm-stroke actuator. All position/volume math was scaled against a stroke length that doesn't physically exist.
- **Unresolved, needs physical calibration:** `ACTUATOR_CAPACITY_ML` (72mL) combined with `MM_PER_ML` (1.9mm/mL) implies 136.8mm of required travel per syringe — more than the real 100mm stroke even at full range. One or both constants need to be re-measured against the actual syringe (dispense a known volume, measure the actual mm the actuator travelled, recompute `MM_PER_ML`).

## Fixes in firmware v2 (`Biopen_firmware_v2.ino`)

1. **Synchronized time-based ramp.** `moveToTargets()` now drives both actuators from a single shared elapsed-time fraction, updated every ~20ms (`TICK_MS`), instead of the integer accumulator. Neither actuator is ever left idle waiting on the other, and the ratio stays proportional throughout the move, not just at the finish.
2. **Settable flow rate.** New `SET_FLOW_RATE` menu step (between Set Ratio and Run Cycle) lets the user dial a rate in mL/s. That sets the duration of each dispense move, clamped so it can never exceed the actuator's physical max speed (`MAX_ACTUATOR_SPEED_MMPS = 6.5`).
3. **Corrected stroke constants.** `STROKE_MM` and `MAX_MM` now both reflect the real 100mm stroke.
4. **Feedback plumbing (currently disabled).** Added `FEEDBACK_A` / `FEEDBACK_B` as placeholder analog pins (A0/A1), an ADC→mm conversion, and a basic `checkForStall()` function that would flag "possible jam" if a commanded move isn't reflected in the real feedback reading. Gated behind `ENABLE_FEEDBACK_MONITORING = false` until the real pin and ADC calibration are confirmed — enabling it before then would produce false jam warnings.
5. **Re-timed auto-home.** The reservoir-empty retraction now uses the same time-based move function at a dedicated `HOMING_SPEED_MMPS`, instead of a blind 8-second delay.

## Open items for the team

- [ ] Trace which Arduino analog pin the PCB's "Black" wire (carrying the actuator's Purple feedback signal) actually lands on — check silkscreen or use a multimeter continuity check from the actuator connector back to the Arduino header. Update `FEEDBACK_A` / `FEEDBACK_B` once known.
- [ ] Calibrate feedback ADC scaling: read raw `analogRead()` values at fully retracted and fully extended, update `FEEDBACK_ADC_FULL_SCALE`.
- [ ] Set `ENABLE_FEEDBACK_MONITORING = true` once the above are confirmed, and tune `STALL_CHECK_MS` / `STALL_MIN_EXPECTED_MOVE_MM`.
- [ ] Re-measure `MM_PER_ML` and/or `ACTUATOR_CAPACITY_ML` against the real syringe — current values are inconsistent with the 100mm actuator stroke.
- [ ] Tune `FLOW_RATE_MAX` (currently a conservative 2.0 mL/s default) upward once real sustainable dispense rates under fluid load are tested.
- [ ] Decide whether `MAX_MM` should stay at the full 100mm stroke or be pulled in a few mm for mechanical end-stop margin.

## Files

- `Biopen_firmware_v2.ino` — revised firmware with the fixes above
