# Mach3 setup

[Back to the README](../README.md)

Tested target: Mach3 R3.043 (32-bit). The ESP32 must run the firmware of the same version as the plugin.

## 1. Install the plugin

1. Copy `Esp32Motion.dll` to `C:\Mach3\PlugIns\`.
2. Start Mach3. In the *Motion Control Hardware PlugIn sensed* window pick **ESP32-Motion-vX.Y.Z** (tick *Don't ask me this again* if you like).
3. Plug the ESP32 into USB. The plugin finds the COM port by itself; the status bar shows `ESP32: connected on COMx - N motors`.
4. Press **RESET**: the ESP32 LED turns on and the motors are enabled.

`Config > Config Plugins > ESP32-Motion > CONFIG` shows the connection state and opens the `.ini` file.

## 2. The `.ini` file

Created on the first run as `C:\Mach3\PlugIns\Esp32Motion.ini`. After editing, press **RESET** in Mach3. Keys marked * are read when Mach3 starts.

| Key | Default | Meaning |
|---|---|---|
| `Port` | `AUTO` | `AUTO` = every COM port, then a Wi-Fi search; `WIFI` = Wi-Fi search only; `WIFI:B2C3` = that board; or fixed: `COM5`, `TCP:192.168.1.50` |
| `LastPort` | - | filled in automatically, tried first next time |
| `Baud` | `921600` | serial speed (must match the firmware) |
| `Motors` | `4` | motors used: 1-4 (the plugin uses at most what the ESP32 reports) |
| `Motor1Axis` ... `Motor6Axis` | `0` ... `5` | Mach3 axis of each motor: 0=X 1=Y 2=Z 3=A 4=B 5=C |
| `EnableInverted` | `1` | `1` = ENABLE active low (most drivers) |
| `SpindlePwmHz` | `1000` | spindle PWM frequency; match your 0-10 V converter |
| `InputFilterUs` | `30` | an input change must last this long (10-2550 us) |
| `SliceMs` * | `4` | Mach3 time slice: `1`, `2` or `4` ms. Shorter = finer path, more USB traffic |
| `BufferMs` | `80` | motion kept ahead of the machine during G-code (= Feed Hold / Stop delay) |
| `JogBufferMs` | `40` | the same while jogging (coasting after a key is released) |
| `MachId` | created once | ID of this Mach3 for pairing: computer name + end of the PC MAC, e.g. `OFICINA-7A31` |
| `MachName` | computer name | name of this Mach3 shown on the board pages (one word) |
| `PairedEsp` | - | board ID of the paired ESP32, filled in automatically |
| `PairOnUsb` | `1` | `1` = connecting an ESP32 by USB pairs it with this Mach3 |
| `WifiBufferMs` | `250` | `BufferMs` used when the link is Wi-Fi ([wifi.md](wifi.md)) |
| `WifiJogBufferMs` | `150` | `JogBufferMs` used when the link is Wi-Fi |
| `MaxStepRate` * | `95000` | steps/s per axis reported to Mach3 (limit for Motor Tuning) |

If motion stutters on a slow or busy PC (*underruns* in the [troubleshooting](troubleshooting.md) guide), raise `BufferMs` to 150-300.

## 3. Motor outputs and tuning

*Config > Ports and Pins > Motor Outputs*: enable X, Y, Z, A as needed. The port/pin numbers there are ignored (the pins are fixed, see [hardware](hardware.md)); only **Step Low Active** and **Dir Low Active** are used: the plugin sends them to the ESP32 as inversions.

*Config > Motor Tuning*: steps per unit, velocity and acceleration as usual. Velocity x steps per unit must stay below `MaxStepRate`.

## 4. Inputs and outputs (Ports and Pins)

All I/O lives on **port 1**:

| ESP32 | Mach3 Ports and Pins |
|---|---|
| IN1 - IN4 | Input Signals, port 1, pin 1 - 4 |
| OUT1 - OUT4 | Output Signals, port 1, pin 1 - 4 |
| MPG A / B | Encoder/MPG's, port 1, pin 10 / 11 |

**Active Low** works as usual: tick it for normally closed switches (the signal is active when the switch opens).

Example for a 3-axis router with 4 inputs:

| Signal (Input Signals) | Enabled | Port | Pin | Active Low | Wiring |
|---|---|---|---|---|---|
| X Home and X-- (shared) | yes | 1 | 1 | yes | NC switch X to IN1 |
| Y Home and Y-- (shared) | yes | 1 | 2 | yes | NC switch Y to IN2 |
| Z Home and Z++ (shared) | yes | 1 | 3 | yes | NC switch Z to IN3 |
| Probe | yes | 1 | 4 | no | touch plate to IN4 |

E-stop: either a physical switch that cuts driver power, or the **EStop** signal on one of the pins.

What the ESP32 does by itself, without waiting for the PC:

| Signal assigned | Action in the pulse interrupt |
|---|---|
| EStop | while active: E-stop, ENABLE off, all outputs off |
| any Limit (X++, X--, ...) | becomes active while moving: E-stop. Already active when you start moving (sitting on the switch): allowed, so you can jog off after RESET |
| Probe | during G31: latches the position at the touch and stops |
| Home | during Ref: latches the position where the switch opens |

Mach3 also sees every input through the normal signals and LEDs.

## 5. Spindle

*Config > Ports and Pins > Spindle Setup*:

- **Relay Control**: Clockwise (M3) = Output #1, Counter-clockwise (M4) = Output #2 if used. Flood (M8) and Mist (M7) on other outputs.
- **Motor Control**: tick *Use Spindle Motor Output* and *PWM Control*. Base frequency is ignored (the PWM frequency is `SpindlePwmHz`).

*Config > Ports and Pins > Output Signals*: enable **Output #1** on port 1 pin 1 (OUT1), Output #2 on pin 2, and so on.

*Config > Spindle Pulleys*: set the max speed the VFD reaches at 10 V. An `S` value of half the max gives 50 % PWM, i.e. 5 V.

### Laser

Wire the laser as in [hardware.md](hardware.md#laser-power-pwm), then in Mach3:

- Spindle Setup: tick *Use Spindle Motor Output* and *PWM Control* (as above). *Relay Control*: M3 = Output #1 if the laser has an enable input.
- *Config > Spindle Pulleys*: max speed **1000** (min 0). Then `S1000` = 100 % power, `S500` = 50 %, `S0` = off. Untick the spindle-speed feedback options.
- Turn the laser on and off with **M3** / **M5**: Mach3 finishes the queued motion before it runs them, so the laser switches at the right place.
- An `S` change inside a run of G1 moves (power changes while moving) takes effect when Mach3 reads the line, up to `BufferMs` (80 ms) before the machine gets there. For engraving with many power changes, lower `BufferMs` (e.g. 30) or use M3/M5 between segments.
- `SpindlePwmHz` = the frequency your laser expects (50-20000 Hz).

## 6. Homing

*Config > Homing/Limits*: per axis, **Speed %** (homing speed = this % of the Motor Tuning velocity) and **Home Neg** (direction). Assign the **Home** signal of each axis to an input (it can share the pin with a limit; during homing that input is not treated as a limit).

**Ref All Home** then, for each axis:

```mermaid
%%{init: {'theme':'base','themeVariables':{'primaryColor':'#7c3aed','primaryTextColor':'#ffffff','primaryBorderColor':'#c4b5fd','lineColor':'#f59e0b','actorBkg':'#0f766e','actorTextColor':'#ffffff','actorBorder':'#5eead4','signalColor':'#f59e0b','signalTextColor':'#f59e0b','noteBkgColor':'#fde68a','noteTextColor':'#1f2937','noteBorderColor':'#b45309','labelBoxBkgColor':'#1d4ed8','labelTextColor':'#ffffff','loopTextColor':'#f59e0b'}}}%%
stateDiagram-v2
  [*] --> Seek: Ref pressed
  Seek: move toward the switch at Speed %
  Seek --> Backoff: switch closes (stop at once)
  Backoff: move back at 1/10 of that speed
  Backoff --> Done: switch opens - position latched in the interrupt
  Done: that point = the axis home position
  Seek --> Failed: E-stop or link lost
  Backoff --> Failed: E-stop or link lost
  Done --> [*]
  Failed --> [*]
```

An axis without a Home signal is just referenced where it stands (the old behaviour).

## 7. Probing (G31)

Assign **Probe** to an input. `G31 Z-10 F50` moves until the touch; the ESP32 latches the exact position (5 us resolution) and stops; the plugin hands the position to Mach3 and discards the rest of the move. If the move ends without a touch, the end point is reported.

Validate the probe results (`#2000`-`#2002`) on your machine with a slow, safe test before relying on them in scripts.

## 8. MPG handwheel

*Config > Ports and Pins > Encoder/MPG's*: enable **MPG #1**, A port 1 pin 10, B port 1 pin 11, *Counts/Unit* to taste (the ESP32 counts 4 per encoder cycle). Use the MPG jog mode of the Mach3 screen (Tab panel) to select the axis and step.

## 9. Messages

Every message the plugin shows starts with `ESP32:`. The full list and what to do is in [troubleshooting](troubleshooting.md#messages).
