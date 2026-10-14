# Biopen — Quixotix Dual Fluid Mixing System

Dual-barrel (2 x 15 mL) biomedical 3D pen. Two Actuonix **L12-100-210-12-I** linear actuators
push the plungers; an ATmega328P board (Arduino-Uno compatible) runs the menu, OLED and motion.

Last updated: 2026-10-14

## Folder layout

| Path | What it is |
|---|---|
| `firmware/Biopen_firmware_v2/` | **Current firmware** — flash this to the pen |
| `tools/Biopen_bringup/` | Bring-up / calibration sketch (serial console: `id`, `dz`, `cal`, `trk`, `ra`/`rb`, `enc`) |
| `reference/original_firmware_v1/` | The firmware the pen shipped with |
| `reference/Biopen_Handoff_v1.md` | First handoff notes from the team (partly superseded, see below) |
| `hardware/Biopen.kicad_pcb` | PCB (Gerber import, no net names) |
| `hardware/Actuonix_L12_Datasheet.pdf` | Actuator datasheet |

## Hardware facts (verified)

- **MCU:** bare ATmega328P, 16 MHz crystal, Uno bootloader. Flash as **Board: Arduino Uno**.
- **Programming:** USB-TTL on J1. TX/RX worked **swapped** relative to the labels. No DTR wire:
  hold the red reset button, click Upload, release when "Uploading..." appears.
- **Pins (traced from the PCB):**

| Function | Pin |
|---|---|
| Actuator A command (Blue) | D9 (OC1A) |
| Actuator B command (Blue) | D10 (OC1B) |
| Actuator A feedback (Purple) | **A1** (ATmega pin 24) |
| Actuator B feedback (Purple) | **A0** (ATmega pin 23) |
| Encoder CLK / DT / button | D2 / D3 / D4 |
| OLED SSD1306 128x32 | A4 SDA / A5 SCL, address 0x3C |
| Actuator power | raw 12 V from the barrel jack |

- **Harness (PCB wire -> actuator lead):** Red -> Red (V+), Orange -> Black (GND),
  Brown -> Blue (signal), Black -> Purple (feedback). Green (4-20 mA) and White (RC) unused.
- **Actuator:** 100 mm stroke, 6.5 mm/s no-load, 80 N, 246 mA stall @ 12 V, **20 % motor duty
  cycle**, feedback 0-3.3 V (raw ~680 retracted -> ~0 extended on a 5 V ADC).

## Things learned the hard way

1. **Input-mode lock.** The L12-I picks its input mode once, when its 12 V comes on. A flat 0 V
   on Blue selects *analog* mode (jumpy, offset, ~5 mm dead zone). The firmware therefore sends a
   2 % pulse train for 2.5 s at boot. **After uploading, unplug and replug the 12 V.**
2. **Dead zone near the end stop.** Commands below ~5.5 mm do nothing, then it jumps ~3.8 mm
   (`dz`, 2026-10-03). So the pen **parks** fully back (0 %) but **dispenses from READY = 8 mm**.
   The first dispense after a park moves PARK -> READY first (~5.7 mm, acts as the purge).
3. **Internal controller deadband.** The actuator waits until it is ~1.3 mm (A) / ~3.4 mm (B)
   behind before moving, so slow moves are stop-start. Fixed in firmware with **lead correction**
   (feedback pushes the command ahead): typical error 1.5-2 mm -> ~0.4 mm, worst stall 4 mm -> ~1 mm.
4. **Feedback noise while motors run** — fixed by averaging 36 ADC samples (~4 ms, whole PWM
   periods) plus a 3-sample median.
5. **Reset = 1 s with no PWM** (bootloader), so the actuators start to retract before the firmware
   runs. Reset therefore always ends in PARK.

## Firmware v2 summary

Menu: Set Volume -> Base (A/B) -> Ratio -> Flow rate -> dispense. Long-press on Set Volume = home/park.

- Time-based synchronized ramp for both actuators (ratio held throughout the move).
- Flow rate in mL/s, limited per ratio by `MAX_SPEED_MMPS` (5.5 mm/s).
- Timer1 PWM at 1 kHz, 16000 counts (0.006 mm resolution).
- Feedback jam detection (5 mm for 1.5 s), lead correction (`KP_LEAD_A = 2.0`, `KP_LEAD_B = 2.5`).
- Serial console (115200, Newline): `run <mL> <A%> <mL/s>`, `home`, `ka`, `kb`, `lm`,
  `lead on/off`, `log on/off`, `show`. A `SCORE` line prints after every move.
- Flash is ~97 % full — anything new needs something trimmed.

## Open items

- [ ] **Run `cal` (bring-up sketch) for the 8-81.3 mm range** and paste the four `FB_*` lines into
      v2 — the current values are estimates.
- [ ] **Measure the barrel stroke** (full -> empty) and set `MM_PER_ML = stroke / 15` and
      `MAX_TRAVEL_MM = stroke - prime travel - 1`. Current `MM_PER_ML = 5.278` is inherited and
      probably ~4.3; `MAX_TRAVEL_MM = 73.3` may be longer than the barrel.
- [ ] Check whether the pushers touch the plungers when parked (decides how much the prime purges).
- [ ] Test with real fluid through the mixer (backpressure, speed, jam thresholds).
- [ ] Swap test (actuator A <-> B connectors) to see whether B's larger deadband is the actuator
      or the board channel.
- [ ] Optional: dedicated "Prime?" screen after refill.
- [ ] Next hardware revision: consider L12-**P** + motor driver (e.g. TB6612) for true closed-loop
      control without the internal controller's deadband.

## Bench-testing a single actuator with an Arduino Uno

See `docs/single_actuator_bench_test.md`.
