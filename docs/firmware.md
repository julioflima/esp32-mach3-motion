# Firmware

[Back to the README](../README.md)

Source: `firmware/Esp32Motion/` (Arduino sketch). The motion core and the protocol are plain C headers shared with the plugin and the tests: `common/motion_core.h`, `common/esp_proto.h` (the sketch folder holds copies; the build checks they are identical).

## Build and flash

The web page of the ESP32 (Wi-Fi setup, status, pairing) is **inside the firmware**: its HTML is text in the sketch files (`.ino` and the `.h` files in the same folder), stored in flash. One **Upload** sends the firmware and the page together; there are no separate HTML files and no LittleFS/SPIFFS upload step.

**Arduino IDE (recommended):**
1. Install the [Arduino IDE](https://www.arduino.cc/en/software) 2.x.
2. *File > Preferences > Additional boards manager URLs*: `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
3. *Tools > Board > Boards Manager*: install **esp32 by Espressif Systems**, version 3.x or newer (CI builds with 4.0.0).
4. Open `firmware/Esp32Motion/Esp32Motion.ino` (keep `esp_proto.h` and `motion_core.h` in the same folder).
5. *Tools > Board*: **ESP32 Dev Module**; *Tools > Port*: the ESP32 port; **Upload**.
6. Optional: *Tools > Serial Monitor* must be closed before Mach3 opens the port.

**Without installing anything:** https://espressif.github.io/esptool-js/ (Chrome or Edge) -> Connect -> flash `Esp32Motion-firmware-full.bin` (from Releases) at address `0x0`.

**Command line:** `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/Esp32Motion`

Flash use is about 24 %, RAM about 11 %.

## Compile options (top of the sketch)

| Define | Default | Meaning |
|---|---|---|
| `NUM_MOTORS` | `4` | motors driven (1-4); the plugin uses `min(NUM_MOTORS, Motors=)` |
| `TICK_HZ` | `200000` | pulse interrupt rate. 200 kHz: 5 us STEP pulses, up to ~99 kHz per axis. 100 kHz: 10 us pulses, up to ~49 kHz |
| `PINS`, `IN_PINS`, `OUT_PINS`, `PIN_*` | see [hardware](hardware.md) | pin map |
| `PWM_BITS` | `10` | spindle PWM resolution |
| `BAUD` | `921600` | must match `Baud=` in the `.ini` |
| `WIFI_ENABLE` | `1` | `0` builds without Wi-Fi ([wifi.md](wifi.md)) |
| `AP_PASS` | `""` (open) | password of the Wi-Fi setup network (8+ characters); the setup network is off once the ESP32 is on your Wi-Fi |

## Architecture

```mermaid
flowchart TB
  subgraph Core1["Core 0 - task comm (with Wi-Fi)"]
    RX["USB serial<br/>frame parser (CRC, resync)"] --> H["handleFrame()<br/>MOVE, CONFIG, IOCFG, OUTPUTS,<br/>PROBE, HOME, ENABLE, ESTOP, SETPOS"]
    H --> RING[("slice buffer<br/>1024 x N x int16")]
    HOME["runHoming()<br/>generates slices"] --> RING
    MPG["readMpg()<br/>PCNT quadrature counter"]
    OUTS["applyOutputs()<br/>OUT1-4, spindle PWM"]
    ST["sendStatus() every 20 ms<br/>STATUS_REPLY + IO_STATUS"]
  end
  subgraph Core0["Core 1 - pulse interrupt alone, 200 kHz"]
    IN["read IN1-IN4<br/>mc_inputs(): filter, E-stop,<br/>limits, probe and home latches"] --> TICK["mc_tick(): watchdog,<br/>DDA, STEP/DIR masks"]
    TICK --> GPIO["GPIO set/clear registers<br/>(ENABLE and outputs off on E-stop)"]
  end
  RING --> TICK
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class RX,H,ST esp
  class RING buf
  class HOME,MPG inp
  class OUTS out
  class IN inp
  class TICK dll
  class GPIO out
  style Core1 fill:#0f766e22,stroke:#14b8a6,stroke-width:2px
  style Core0 fill:#7c3aed22,stroke:#8b5cf6,stroke-width:2px
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

- The **pulse interrupt** runs **alone on core 1**. USB, Wi-Fi, parsing, homing, the MPG, the web page and the status reports run on **core 0**, in the task `comm` (every 1 ms) next to the Wi-Fi stack. Neither side can starve the other.
- History: up to 0.7.2 the pulse interrupt shared core 0 with Wi-Fi and could trip the interrupt watchdog (restart loop). In 0.7.3-0.9.0 the communication shared core 1 with the pulse interrupt; while the motors moved it got too little time, and over Wi-Fi the watchdog stopped the machine when jogging. Fixed in 0.8.1 / 0.9.1.
- **Safety net:** if the last restart was a crash, a watchdog or a power dip, the ESP32 starts without Wi-Fi (USB only) so it can never restart in a loop. Power it off and on to try Wi-Fi again.
- Pins are written through the GPIO set/clear registers in one go per tick.

## Pulse generation

Each slice (4 ms by default) says how many steps each axis makes. Inside the slice the interrupt spreads them with a **centered DDA** (Bresenham):

- a STEP pulse lasts exactly one tick (5 us at 200 kHz);
- two steps are never back to back, so the maximum is `ticks per slice / 2 - 1` steps per slice (399 per 4 ms = 99.75 kHz);
- the first step of a slice comes at least one tick after a DIR change and the last one ends at least one tick before the next change (DIR setup and hold);
- steps above the per-slice maximum are carried over to the next slice, never lost.

The automatic tests check all of this, plus exact step counts, on every build at both 100 kHz and 200 kHz.

## Safety

| Event | Reaction (inside the interrupt unless noted) |
|---|---|
| No valid frame from the PC for 150 ms | E-stop (watchdog), even if the main loop hangs |
| A MOVE packet missing (sequence gap) | E-stop: the position can no longer be trusted |
| EStop input active | E-stop while active |
| Limit input becomes active while moving | E-stop |
| Any E-stop | buffer flushed, no new pulse starts, a pulse already started just ends, DIR does not change, ENABLE off, OUT1-4 off, spindle PWM 0 |
| Level inversion change (STEP/DIR/ENABLE/inputs) | only accepted while the motors are disabled, so a level change never becomes a step |

The E-stop stays latched until Mach3 sends ENABLE (the RESET button). The reason is reported to the plugin (`EPF_WATCHDOG`, `EPF_SEQ_ERR`, `EPF_INPUT` with `EPIO_ESTOP_INPUT` or `EPIO_LIMIT_TRIP`).

## Inputs

IN1-IN4 are read every tick (5 us). A change must last `InputFilterUs` (default 30 us) to be accepted. The roles (E-stop mask, limit mask, inversion) come from the plugin, which derives them from Mach3 *Ports and Pins*.

## Homing

Started by the `HOME` command (motor, direction, input, fast and slow rates, acceleration, max travel):

1. **Seek**: moves toward the switch, ramping up to the fast rate, keeping only ~32 ms of motion queued.
2. The interrupt sees the switch close: stops at once (buffer flushed).
3. **Back off**: moves the other way at the slow rate.
4. The interrupt sees the switch open: latches that motor position exactly and stops. State `DONE`, position in `IO_STATUS.homePos`.

If the switch is already closed at the start, the seek is skipped. E-stop, disable or exceeding the max travel end the sequence with `FAIL`. While homing, the home input is not treated as a limit.

## Probing

`PROBE arm` selects the probe input. On its activation edge the interrupt copies all positions to `probePos`, sets `EPIO_PROBE_HIT`, disarms and stops the motion (no E-stop).

## Outputs, spindle and MPG

- `OUTPUTS` sets OUT1-OUT4 and the spindle duty (0-1000 per mille). Outputs are high when on.
- Spindle PWM on GPIO33 through the LEDC peripheral, frequency from `IOCFG` (default 1 kHz), 10-bit resolution.
- The MPG uses the hardware pulse counter (PCNT) in full quadrature with a 1 us glitch filter; the count is reported as a 32-bit value.

## Status LED

| LED | Meaning |
|---|---|
| off | connected, motors disabled (press RESET in Mach3) |
| on | enabled |
| blinking | E-stop |
