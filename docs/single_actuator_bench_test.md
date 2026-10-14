# Bench test: one L12-I actuator + Arduino Uno + 9 V battery

Uses `tools/Biopen_bringup/Biopen_bringup.ino` unchanged — its "actuator A" is D9 / A1, the same
pins as on the Biopen PCB.

## Actuator leads (L12-I, 6 wires in two connectors)

| Lead | Colour | Function | Connect to |
|---|---|---|---|
| 1 | Green | 4-20 mA input | **nothing** |
| 2 | Blue | 0-5 V / PWM position command | **Uno D9** |
| 3 | Purple | Position feedback 0-3.3 V | **Uno A1** |
| 4 | White | RC servo input | **nothing** |
| 5 | Red | V+ (12 V model) | **9 V battery +** |
| 6 | Black | Ground | **9 V battery -** AND **Uno GND** |

```
 9V battery (+) ─────────────────────── Red     (actuator)
 9V battery (-) ──┬──────────────────── Black   (actuator)
                  └──────────────────── GND     (Uno)       <- common ground, essential
 Uno D9  ────────────────────────────── Blue    (actuator)
 Uno A1  ────────────────────────────── Purple  (actuator)
 Uno USB ────────── PC (powers the Uno and gives the Serial Monitor)
 Green, White: leave unconnected
```

Rules:
- **Common ground**: battery minus must also go to an Uno GND pin, otherwise the PWM and feedback
  signals have no reference and the actuator behaves randomly.
- **Never** connect the battery + to the Uno's 5 V pin. Power the Uno from USB only.
- Only one command input (Blue). Green and White must stay unconnected or the actuator may pick
  the wrong input mode.

## About the 9 V battery

The actuator is the 12 V model. On 9 V it should work but runs at roughly 3/4 speed (~4.5-5 mm/s)
and with less force. A PP3 9 V battery sags under the motor current and drains quickly, so expect
it to slow down over a session. Fine for a no-load bench test; for anything longer use a 12 V,
>= 1 A adapter. Calibration (`cal`) values taken on 9 V should still be valid on 12 V (the feedback
is ratiometric to the actuator's internal reference), but re-check on 12 V before relying on them.

## Order of operations (matters!)

1. Battery **disconnected**. Plug the Uno into USB, select **Board: Arduino Uno**, upload
   `Biopen_bringup.ino`.
2. Open the Serial Monitor: **115200 baud, Newline**.
3. **Now** connect the 9 V battery. The actuator chooses its input mode at its own power-up and
   must see the PWM pulses from D9 at that moment (a flat 0 V selects analog mode). If the battery
   was already connected, unplug and reconnect it.

## Tests

| Command | Expected |
|---|---|
| `r` | A1 raw value, steady. ~680 near fully retracted, falling as it extends |
| `a 20` then `r` | Rod extends to ~20 % of stroke, raw ~545 |
| `a 50` / `a 8` | Moves to half stroke / back near READY |
| `dz` | Table: nothing below ~5 mm commanded, then a jump, then tracking |
| `cal` | Prints `FB_A_RAW_HOME` / `FB_A_RAW_FULL` (ignore the B lines — A0 is floating) |
| `trk 1` | Logs command vs actual during a 20 mm ramp at 1 mm/s (shows stop-start behaviour) |

The B columns read A0, which is unconnected on this bench setup: ignore them. `OLED NOT found` at
boot is expected without the display.

Safety: keep the rod free (it pushes up to 80 N), and respect the 20 % duty cycle — rest the
actuator between long moves.
