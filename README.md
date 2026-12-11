# ESP32 Motion for Mach3

**Drive 1 to 6 stepper motors from Mach3 using a cheap ESP32 as a USB motion controller.**

## Downloads (always the newest build)
- **Mach3 plugin:** [Esp32Motion.dll](https://github.com/julioflima/esp32-mach3-motion/releases/download/latest/Esp32Motion.dll) - copy to `C:\Mach3\PlugIns\`
- **ESP32 firmware (full image, flash at 0x0):** [Esp32Motion-firmware-full.bin](https://github.com/julioflima/esp32-mach3-motion/releases/download/latest/Esp32Motion-firmware-full.bin)
- Fixed versions (v0.5.0, ...): [Releases](https://github.com/julioflima/esp32-mach3-motion/releases) - what changed: [CHANGELOG](CHANGELOG.md)
- The links above point to the newest build of `main` (tag `latest`, updated on every commit).

This project replaces the "Mach3 USB Interface" boards (the ones that use the `RnRMotion.dll` plugin and show up in Mach3 as *RnRMotionControllerECO-V2.0*) with a plain **ESP32 DevKit**, with **open source** on both sides: the Mach3 plugin and the ESP32 firmware.

The ESP32 only has the outputs that matter: **STEP** and **DIR** for each motor (plus an optional ENABLE).

---

## The idea

Mach3 was designed to generate pulses through the PC parallel port. Modern PCs no longer have one (and Windows is not real-time), so **external motion** boards appeared: Mach3 computes the trajectory and a plugin hands it to a board that generates the pulses with hardware timing.

`RnRMotion.dll` does exactly that, but with a closed USB protocol that only works with its own board. This project does the same with an open protocol and an ESP32:

```
+---------------- PC (Windows) -----------------+         +---------- ESP32 ----------+
|                                               |         |                           |
|  Mach3 --> trajectory planner                 |         |  buffer of 1024 slices    |
|              |  (external mode EX_VMS:        |   USB   |          |                |
|              |   "steps per 4 ms slice")      |  serial |  100 kHz timer (DDA)      |
|              v                                | 921600  |          |                |
|  Esp32Motion.dll --> slices {dX, dY, ...} ----+-------->|  STEP/DIR motor X --> driver
|        ^                                      |         |  STEP/DIR motor Y --> driver
|        +---- actual position / status <-------+---------|                           |
+-----------------------------------------------+         +---------------------------+
```

1. **Mach3** interprets the G-code and, in the `EX_VMS` external motion mode, splits the path into **4 ms slices**, stating how many steps each axis must make in each slice (acceleration, deceleration and *Motor Tuning* speeds already applied).
2. The **plugin** (`Esp32Motion.dll`) reads those slices, rounds them to whole steps (keeping the fraction so no precision is lost) and sends them to the ESP32 in CRC-protected packets. It also handles **jog** and axis referencing.
3. The **ESP32** stores the slices in a buffer and, in a 100 kHz interrupt, spreads the steps of each slice evenly (DDA/Bresenham), producing clean STEP/DIR pulses.
4. The ESP32 reports back the **actual position** and the free buffer space; the plugin uses this for flow control and to update the Mach3 **DROs**.

### Why time slices?
It is the same model Mach3 used on the parallel port, just "packaged": all the trajectory math stays in Mach3 (which already does it well), and the ESP32 only has to be punctual. This keeps the firmware small, predictable and easy to audit.

### Automatic detection
With `Port=AUTO` (default) the plugin finds the ESP32 by itself:
1. A background thread (Mach3 never freezes) lists the COM ports from the Windows registry, trying `LastPort` first.
2. For each port it sends a 4-byte HELLO every 200 ms for up to 1.2 s.
3. A port is accepted only if it answers with a STATUS_REPLY with a valid CRC, a motor count between 1 and 6 and the exact length for that count.
4. The plugin then opens it, saves `LastPort` in the `.ini`, sends the configuration and the current DRO position, and enables the motors.
5. If the cable is unplugged, Mach3 goes to E-stop at once; after 2 s the port is closed and the search starts again.

### Multi-axis jog
Mach3 reports each arrow key separately (`JogOn` on press, `JogOff` on release). The plugin handles **each motor independently**:
- up arrow starts the Y motor; while held, right arrow also starts X (diagonal move);
- releasing one arrow decelerates **only** that motor; the other keeps going;
- reversing a motor while it moves makes it decelerate to zero and go the other way;
- each motor has its own ramp (*Motor Tuning* speed and acceleration, jog %, Shift = full speed).

### Safety
- **E-stop** in Mach3: the plugin stops at once and the ESP32 flushes its buffer.
- **ESP32 watchdog (inside the interrupt):** 150 ms without a valid packet from the PC -> E-stop. Works even if the ESP32 main loop hangs.
- **Acknowledge of every packet:** every motion packet is numbered. A missing one on the ESP32 -> E-stop; no acknowledge on the PC within 150 ms -> E-stop in Mach3.
- **No edges after a failure:** in E-stop no new pulse starts and DIR does not change; a pulse already started only finishes (returns to idle), with no extra step. ENABLE is switched off inside the interrupt.
- **Safe level changes:** STEP/DIR/ENABLE inversion is only applied while the motors are disabled, so a level change can never become a step on the driver.
- The E-stop stays **latched** until RESET is pressed in Mach3.
- The plugin keeps at most **0.5 s** of motion "ahead" (0.2 s while jogging), so Stop/Reset latency is short.

---

## Specifications

| Item | Value |
|---|---|
| Motors | 1 to 6 (`NUM_MOTORS` in the firmware and `Motors=` in the .ini; default 2 = X and Y) |
| Outputs | STEP + DIR per motor, optional ENABLE |
| Max step rate | ~45 kHz per motor (limit reported to Mach3) |
| STEP pulse width | 10 us |
| DIR setup before STEP | >= 10 us |
| Link | USB (serial, 921600 baud) |
| Time slice | 4 ms |
| Board | ESP32 DevKit (ESP32-WROOM-32) |
| Mach3 | R3.043 (32-bit) |

---

## Repository layout

| Folder | Contents |
|---|---|
| `common/` | Serial protocol (`esp_proto.h`) and pulse generator (`motion_core.h`), shared by plugin, firmware and tests |
| `firmware/Esp32Motion/` | ESP32 program (Arduino IDE) |
| `plugin/` | Mach3 plugin (32-bit Windows DLL, C++); every user-facing text is in `Messages.h` |
| `tools/` | Tool to test the ESP32 without Mach3 |
| `tests/` | Automatic tests of the pulse generator and protocol |
| `.github/workflows/` | Builds the DLL and firmware on GitHub and publishes the releases |

---

## ESP32 wiring

| Signal | GPIO |
|---|---|
| Motor 1 (X) - STEP / DIR | 25 / 26 |
| Motor 2 (Y) - STEP / DIR | 18 / 19 |
| Motor 3 (Z) - STEP / DIR | 27 / 14 |
| Motor 4 (A) - STEP / DIR | 16 / 17 (not on WROVER boards) |
| Motor 5 (B) - STEP / DIR | 32 / 33 |
| Motor 6 (C) - STEP / DIR | 21 / 22 |
| ENABLE (optional, active low, shared) | 23 |
| Status LED (on = enabled, blinking = E-stop) | 2 |

Only the first `NUM_MOTORS` motors are used. Connect the **ESP32 GND** to the GND/COM of the drivers. The ESP32 runs at **3.3 V**: most opto-isolated drivers (TB6600, DM542, etc.) work with STEP+/DIR+ on 3.3 V and STEP-/DIR- on the GPIOs (or the other way round, depending on the driver). If a driver needs 5 V, use a buffer such as a 74HCT245.

---

## How to use

### 1. Flash the ESP32
1. Install the Arduino IDE and the **esp32** board package (3.x or newer; built with 4.0.0).
2. Open `firmware/Esp32Motion/Esp32Motion.ino`.
3. Board: **ESP32 Dev Module**. Upload.

Or flash `Esp32Motion-firmware-full.bin` at address `0x0` with https://espressif.github.io/esptool-js/ (no install needed).

### 2. Install the plugin
1. Download `Esp32Motion.dll` from **Releases**.
2. Copy it to `C:\Mach3\PlugIns\`.
3. Plug the ESP32 into USB and start Mach3. Pick **ESP32-Motion** in the "Motion Control Hardware PlugIn sensed" window.
4. **Done - the COM port is detected automatically** (status bar shows `ESP32: connected on COMx - N motors` and the ESP32 LED turns on). Press **RESET** in Mach3 to enable the motors.
   - On the first run `C:\Mach3\PlugIns\Esp32Motion.ini` is created:
     ```ini
     [ESP32]
     Port=AUTO          ; or a fixed port, e.g. COM5
     LastPort=COM5      ; filled in automatically; tried first next time
     Baud=921600
     Motors=2
     Motor1Axis=0       ; 0=X 1=Y 2=Z 3=A 4=B 5=C
     Motor2Axis=1
     EnableInverted=1
     ```
   - If Windows shows no COM port for the ESP32, install the driver of the board USB chip (CP2102 or CH340).
   - Close the Arduino IDE Serial Monitor: a COM port can only be used by one program at a time.
   - The detection sends a short 4-byte packet to every free port. If another sensitive serial device is connected to the PC, set a fixed port (`Port=COM5`) so the others are not probed.
5. Set up **Motor Tuning** (steps per unit, speed, acceleration) as usual. STEP/DIR inversion: *Ports and Pins > Motor Outputs > Low Active*.

### Messages in Mach3
Every message comes from a single catalog (`plugin/Messages.h`), in English and plain ASCII, following the pattern `ESP32: <what happened> - <what to do>`.

| Situation | Message |
|---|---|
| Connected | `ESP32: connected on COM5 - 2 motors` |
| Not found | `ESP32: not found on any COM port - check the USB cable and driver` |
| Cable lost | `ESP32: no communication - check the USB cable and COM port` |
| Watchdog | `ESP32: watchdog, PC stopped communicating - press RESET` |
| Lost packet | `ESP32: motion packet lost - press RESET` |

### 3. Test without Mach3
Close Mach3 (a COM port can only be used by one program at a time) and run:
```bash
pip install pyserial
python tools/esp32_test.py AUTO --steps 3200 -1600            # finds the ESP32 and moves motors 1 and 2
python tools/esp32_test.py COM5 --steps 3200 0 800 --speed 4000 --accel 20000
```
The tool does the same as the plugin (HELLO, CONFIG, ENABLE, 4 ms slices with a ramp) and at the end checks that the position reported by the ESP32 matches the requested one.

---

## Project standard

- All files are **English** and **plain ASCII** (no accents or other non-ASCII characters). The build fails if any file breaks this rule.
- Every text shown to the user lives in `plugin/Messages.h`.
- Always use the DLL and the firmware **from the same version**.

## Status

**First version, under test.** The firmware and protocol have automatic tests; the plugin builds on GitHub Actions but still has to be validated on a real machine with Mach3. Please open an *issue* with what you find.

Not implemented yet: home/limit switches (the ESP32 only has outputs), probing, spindle/coolant outputs.

## Credits

- Mach3 plugin interface: ArtSoft / Newfangled Solutions and the *Mach Plugin Wizard* (Edward D. Bryson).
- The SDK headers used in the build come from the open **[step2mach](https://github.com/jarekkt/step2mach)** project (MIT), which was also the reference for the `EX_VMS` mode. They are downloaded automatically during the build and are not part of this repository.
