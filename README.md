# ESP32 Motion for Mach3

**An open-source Mach3 USB motion controller built on a plain ESP32 DevKit - an alternative to the closed "Mach3 USB 4-axis" boards (plugin `RnRMotion.dll`).**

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

## How it works

```mermaid
flowchart TB
  subgraph PC["PC - Windows"]
    M3["Mach3<br/>trajectory planner<br/>EX_VMS: steps per 4 ms slice"]
    DLL["Esp32Motion.dll<br/>pump thread every 2 ms<br/>I/O, homing, probing, jog"]
    M3 -- "slices, signals, spindle" --> DLL
    DLL -. "position, inputs, MPG" .-> M3
  end
  DLL <-->|"USB serial 921600<br/>CRC, ack, watchdog"| C1
  subgraph ESP["ESP32"]
    C1["Core 1<br/>USB parser, homing, MPG, outputs"]
    BUF[("buffer<br/>1024 slices")]
    C0["Core 0<br/>200 kHz pulse interrupt<br/>DDA + input filter + safety"]
    C1 --> BUF --> C0
  end
  SW["Switches<br/>limits, home, E-stop, probe"] --> C0
  C0 --> DRV["Stepper drivers<br/>STEP / DIR / ENABLE"]
  C0 --> OUT["OUT1-OUT4<br/>spindle PWM"]
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class M3 pc
  class DLL dll
  class C1,C0 esp
  class BUF buf
  class DRV,OUT out
  class SW inp
  style PC fill:#1e3a8a22,stroke:#3b82f6,stroke-width:2px
  style ESP fill:#0f766e22,stroke:#14b8a6,stroke-width:2px
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

1. **Mach3** plans the path and, in the external motion mode `EX_VMS`, hands out how many steps each axis must make in each time slice.
2. **The plugin** turns the slices into whole steps (keeping the fraction), sends them in CRC-protected, numbered packets, and bridges inputs, outputs, spindle, MPG, homing and probing to Mach3.
3. **The ESP32** queues the slices and, in a 200 kHz interrupt on its own CPU core, spreads the steps evenly (DDA) into clean STEP/DIR pulses. The same interrupt filters the inputs and stops the machine on E-stop or limit at once.
4. The ESP32 reports the actual position, inputs and MPG count back; Mach3 DROs and signals follow.

## ESP32 pin map

![ESP32 pin map](docs/esp32-pinout.svg)

The ESP32 runs at 3.3 V: inputs, outputs and the spindle signal need the small interface circuits described in [docs/hardware.md](docs/hardware.md).

## Quick start

1. **Flash the ESP32** - open https://espressif.github.io/esptool-js/, connect the board, flash `Esp32Motion-firmware-full.bin` at `0x0`. (Or Arduino IDE: open `firmware/Esp32Motion/Esp32Motion.ino`, board *ESP32 Dev Module*, upload.)
2. **Install the plugin** - copy `Esp32Motion.dll` to `C:\Mach3\PlugIns\`, start Mach3 and pick **ESP32-Motion** in the *Motion Control Hardware PlugIn sensed* window.
3. **Connect** - the COM port is found automatically. Press **RESET** in Mach3: the ESP32 LED turns on.
4. **Configure Mach3** - Motor Tuning as usual; inputs and outputs on *port 1, pins 1-4*; MPG on *port 1, pins 10/11*. See [docs/mach3-setup.md](docs/mach3-setup.md).

## Documentation

| Guide | Contents |
|---|---|
| [Hardware](docs/hardware.md) | Pin map, interface circuits (inputs, outputs, drivers, spindle, MPG), power and grounds |
| [Mach3 setup](docs/mach3-setup.md) | Plugin install, `.ini` keys, Ports and Pins, spindle, homing, probing, MPG, tuning |
| [Firmware](docs/firmware.md) | Build and flash, compile options, cores and timing, safety, homing and probing |
| [Plugin](docs/plugin.md) | Threads, motion path, jog, auto detection, messages |
| [Protocol](docs/protocol.md) | Serial frames, every message, flow control, compatibility |
| [Development](docs/development.md) | Repository layout, builds, tests, CI, releases, project standard |
| [Troubleshooting](docs/troubleshooting.md) | Messages, checklist for a misbehaving motor |

## Status

Builds and automatic tests pass on every commit. **Not yet validated on a real machine with Mach3**: please report what you find in an *issue*. Items that most need real-machine checks: probing results (G31 variables), MPG jog, spindle speed scaling.

## Credits

- Mach3 plugin interface: ArtSoft / Newfangled Solutions and the *Mach Plugin Wizard* (Edward D. Bryson).
- The Mach3 SDK headers used in the build come from the open **[step2mach](https://github.com/jarekkt/step2mach)** project (MIT), also the reference for the `EX_VMS` mode. They are downloaded during the build and are not part of this repository.
