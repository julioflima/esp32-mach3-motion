# ESP32 Motion for Mach3 - open-source Mach3 USB motion controller (ESP32 plugin + firmware)

**An open-source Mach3 USB motion controller built on a plain ESP32 DevKit - an alternative to the common 4-axis "Mach3 USB Interface Board" (RnR Motion Controller, 100 kHz, sold under many brands), which works only with its closed plugin `RnRMotion.dll`.**

> **[Start here: how to use it ->](#start-here)** | [Downloads](#downloads) | [Wi-Fi](docs/wifi.md) | [FAQ](#faq)

Mach3 plugin (Windows DLL) + ESP32 firmware, both open source, with the same features as those boards and a faster, safer motion path.

## About Mach3

[Mach3](https://www.machsupport.com/software/mach3/) is the Windows CNC control software from **ArtSoft / Newfangled Solutions**. It reads G-code, plans the tool path and drives the machine; on its own it only talks to a PC parallel port. Motion controller plugins such as this one let Mach3 drive the motors over USB instead.

![Mach3 main screen (Program Run)](docs/mach3-screen.png)

*Mach3 main screen (Program Run, profile Mach3Mill). Mach3 is software by ArtSoft / Newfangled Solutions.*

- Official page and download: https://www.machsupport.com/software/mach3/
- Install and configuration manual: https://www.machsupport.com/ftp/Docs/Mach3Mill_Install_Config.pdf
- Mach3 is a commercial product (demo mode limited to 500 lines of G-code until licensed). This project is not affiliated with ArtSoft.

## Downloads

| File | What it is |
|---|---|
| [Esp32Motion.dll](https://github.com/julioflima/esp32-mach3-motion/releases/latest/download/Esp32Motion.dll) | Mach3 plugin - copy to `C:\Mach3\PlugIns\` |
| [Esp32Motion-firmware-full.bin](https://github.com/julioflima/esp32-mach3-motion/releases/latest/download/Esp32Motion-firmware-full.bin) | ESP32 firmware, full image - flash at `0x0` |

All versions: [Releases](https://github.com/julioflima/esp32-mach3-motion/releases) - changes: [CHANGELOG](CHANGELOG.md). Always use the DLL and the firmware **from the same version**.

## Features

| Feature | ESP32 Motion |
|---|---|
| Axes | X, Y, Z, A |
| Connection | USB, and Wi-Fi as a second link (setup page on the phone, automatic search) |
| Max step rate | ~99 kHz per axis, all axes at once |
| STEP pulse / DIR setup | 5 us / >= 5 us (10 us with `TICK_HZ 100000`) |
| Inputs | 4 (IN1-IN4), 5 us sampling, digital filter |
| Outputs | 4 (OUT1-OUT4), switched off inside the interrupt on E-stop |
| Spindle speed | PWM to a 0-10 V converter, frequency configurable |
| MPG handwheel | yes, hardware quadrature counter |
| Homing / probing | switch edges latched by the ESP32 interrupt (no USB delay) |
| E-stop / limits | stop inside the ESP32 interrupt, then Mach3 is told |
| Link watchdog | 150 ms; numbered and acknowledged motion packets |
| Motion ahead of the machine | 80 ms by default (fast Feed Hold / Stop) |
| Open source | yes: plugin and firmware |

## Why use it instead of a Mach3 USB Interface Board

The common 4-axis Mach3 USB Interface Board ("RnR Motion Controller", plugin `RnRMotion.dll`) is a closed box: if it misbehaves, nobody can look inside. ESP32 Motion does the same job with parts you can see, change and replace for a few dollars.

| | Mach3 USB Interface Board (`RnRMotion.dll`) | ESP32 Motion |
|---|---|---|
| Source code | closed (plugin and board) | **open**: plugin, firmware, protocol |
| Controller cost | board ~USD 50-70 | **ESP32 DevKit ~USD 5-10** (+ interface parts) |
| If it breaks | buy the same board again | any ESP32 DevKit, flash it in a minute |
| Connection | USB | **USB and Wi-Fi** |
| Axes / max step rate | 4 / 100 kHz | 4 / ~99 kHz (all axes at once) |
| Lost-link protection | not documented | **watchdog in the ESP32 interrupt** (150 ms USB, 400 ms Wi-Fi), numbered and acknowledged packets |
| E-stop and limits | through Mach3 | **inside the ESP32 interrupt**, then Mach3 is told |
| Homing and probe position | not documented | **latched in the interrupt** at the switch edge |
| Feed Hold / Stop delay | fixed by the plugin | **configurable** (`BufferMs`, 80 ms default on USB) |
| Port setup | pick the COM port | **automatic** (USB, then Wi-Fi) |
| Input isolation and 0-10 V spindle output | **on the board** | external circuits ([docs/hardware.md](docs/hardware.md)): optocouplers and a PWM to 0-10 V converter |

Honest limits: the interface circuits must be built or bought separately, and the project has not yet been proven on many machines. Feedback from real use is welcome.

## How it works

![How a move travels from G-code to the motor](docs/how-it-works.svg)

1. **Your G-code** says where to go and how fast.
2. **Mach3** plans the path (speed up, cruise, slow down) and cuts it into 4 ms slices: how many steps each axis makes in each slice.
3. **The plugin** (`Esp32Motion.dll`) packs the slices into numbered packets with a CRC check and sends them over USB, about 80 ms ahead of the machine.
4. **ESP32 core 1** checks each packet, confirms it (ack) and puts the slices in a queue.
5. **ESP32 core 0** runs 200,000 times per second and turns each slice into evenly spaced STEP pulses plus the DIR level. The same code reads the switches: limit, E-stop or a lost link stop the pulses in microseconds.
6. **The drivers** move the motors one (micro)step per pulse.

Every 20 ms the ESP32 sends the real position, the inputs and the MPG count back, so the Mach3 DROs and LEDs follow the machine. The full technical diagrams are in [docs/firmware.md](docs/firmware.md) and [docs/plugin.md](docs/plugin.md).

## ESP32 pin map

![ESP32 pin map](docs/esp32-pinout.svg)

The ESP32 runs at 3.3 V: inputs, outputs and the spindle signal need the small interface circuits described in [docs/hardware.md](docs/hardware.md).

## Start here

How to use it, in five steps:

1. **Download** the project: **[esp32-mach3-motion-main.zip](https://github.com/julioflima/esp32-mach3-motion/archive/refs/heads/main.zip)** and unzip it (right click > *Extract All*). It has everything:

   | In the ZIP | What it is | Used in |
   |---|---|---|
   | `bin/Esp32Motion.dll` | the Mach3 plugin, already compiled | step 3 |
   | `firmware/Esp32Motion/Esp32Motion.ino` | the ESP32 firmware for the Arduino IDE | step 2 |
   | `bin/Esp32Motion-firmware-full.bin` | the same firmware, ready to flash without the Arduino IDE | step 2 (alternative) |

   The files can also be downloaded one by one from [Downloads](#downloads). Older versions: [Releases](https://github.com/julioflima/esp32-mach3-motion/releases).

2. **Flash the ESP32 with the Arduino IDE** (recommended):
   1. Install the [Arduino IDE](https://www.arduino.cc/en/software) (version 2).
   2. *File > Preferences > Additional boards manager URLs*: add `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
   3. *Tools > Board > Boards Manager*: search **esp32** and install **esp32 by Espressif Systems** (3.x or newer).
   4. *File > Open*: `firmware/Esp32Motion/Esp32Motion.ino` from the unzipped folder.
   5. *Tools > Board*: **ESP32 Dev Module**; *Tools > Port*: the ESP32 COM port. Press **Upload**.

   *Alternative without installing anything:* open https://espressif.github.io/esptool-js/ in Chrome or Edge, press *Connect*, and flash `Esp32Motion-firmware-full.bin` (from [Downloads](#downloads)) at address `0x0`.
3. **Install the plugin** - copy `bin/Esp32Motion.dll` to `C:\Mach3\PlugIns\`, start Mach3 and pick **ESP32-Motion** in the *Motion Control Hardware PlugIn sensed* window.
4. **Connect by USB** - plug the ESP32 into the PC with a USB data cable. The plugin finds its COM port automatically (no port to choose). Press **RESET** in Mach3: the ESP32 LED turns on. Wi-Fi also works, as a second link: see [docs/wifi.md](docs/wifi.md).
5. **Configure Mach3** - Motor Tuning as usual; inputs and outputs on *port 1, pins 1-4*; MPG on *port 1, pins 10/11*. See [docs/mach3-setup.md](docs/mach3-setup.md).

## Documentation

| Guide | Contents |
|---|---|
| [Hardware](docs/hardware.md) | Pin map, interface circuits (inputs, outputs, drivers, spindle, MPG), power and grounds |
| [Mach3 setup](docs/mach3-setup.md) | Plugin install, `.ini` keys, Ports and Pins, spindle, homing, probing, MPG, tuning |
| [Firmware](docs/firmware.md) | Build and flash, compile options, cores and timing, safety, homing and probing |
| [Plugin](docs/plugin.md) | Threads, motion path, jog, auto detection, messages |
| [Wi-Fi](docs/wifi.md) | Joining your network, connecting Mach3 over Wi-Fi, safety margins |
| [Protocol](docs/protocol.md) | Serial frames, every message, flow control, compatibility |
| [Development](docs/development.md) | Repository layout, builds, tests, CI, releases, project standard |
| [Troubleshooting](docs/troubleshooting.md) | Messages, checklist for a misbehaving motor |

## FAQ

**Can an ESP32 replace a Mach3 USB motion card?**
Yes. Flash the firmware to any ESP32 DevKit, copy `Esp32Motion.dll` to the Mach3 `PlugIns` folder and the ESP32 becomes a 4-axis USB motion controller with STEP/DIR outputs.

**Is this an alternative to RnRMotion.dll / the "Mach3 USB 4-axis" boards?**
It does the same job (USB motion control for Mach3, with inputs, outputs, spindle, MPG, homing and probing), but both the plugin and the firmware are open source. It is not compatible with `RnRMotion.dll`; use the plugin from this project.

**Does it work without a parallel port?**
Yes. Mach3 talks to the ESP32 over USB only, so it runs on laptops and modern PCs without an LPT port.

**Which stepper drivers can I use?**
Any driver with STEP/DIR inputs (TB6600, DM542, DM556, servo drivers in pulse mode, ...), through the 5 V buffer shown in [docs/hardware.md](docs/hardware.md).

**What is the maximum step rate?**
About 99 kHz per axis, on all axes at the same time.

**Can Mach3 control the ESP32 over Wi-Fi?**
Yes, as a second link next to USB. The ESP32 joins your network from a setup page on the phone and the plugin finds it automatically. Wi-Fi uses larger safety margins (400 ms watchdog); see [docs/wifi.md](docs/wifi.md).

**Does it work with Mach4 or GRBL senders?**
No. This project is a Mach3 plugin. Mach4 and GRBL use different interfaces.

## Status

Builds and automatic tests pass on every commit. **Not yet validated on a real machine with Mach3**: please report what you find in an *issue*. Items that most need real-machine checks: probing results (G31 variables), MPG jog, spindle speed scaling.

## Credits

- Mach3 plugin interface: ArtSoft / Newfangled Solutions and the *Mach Plugin Wizard* (Edward D. Bryson).
- The Mach3 SDK headers used in the build come from the open **[step2mach](https://github.com/jarekkt/step2mach)** project (MIT), also the reference for the `EX_VMS` mode. They are downloaded during the build and are not part of this repository.
