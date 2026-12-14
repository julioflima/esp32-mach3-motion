# Versions and pin maps

Every version has its own pin map; each picture shows the version it belongs to. Pick the one that matches the firmware on your ESP32 (the Mach3 plugin name shows it, e.g. `ESP32-Motion-v0.9`). Downloads: [Releases](https://github.com/julioflima/esp32-mach3-motion/releases) - each release from 0.8.0 on also carries its pin map (`Esp32Motion-pinout.svg`).

This is the **v0.9 preview** branch. The stable version is on the [main branch](https://github.com/julioflima/esp32-mach3-motion).

| Version | What changed for the wiring | Pin map |
|---|---|---|
| **v0.9.1** | Preview, fix: Wi-Fi jog stopped the machine. Same pins as 0.6.0. | [esp32-pinout-v0.9.1.svg](pinout/esp32-pinout-v0.9.1.svg) |
| **v0.9.0** | Preview: several machines and Mach3 on one network, pairing. Same pins as 0.6.0 (the BOOT button, GPIO0, confirms pairing). | [esp32-pinout-v0.9.0.svg](pinout/esp32-pinout-v0.9.0.svg) |
| **v0.8.0** | USB + simple Wi-Fi (ad hoc: the PC joins the ESP32 network). Same pins as 0.6.0. | [esp32-pinout-v0.8.0.svg](pinout/esp32-pinout-v0.8.0.svg) |
| **v0.7.4** | Fix: Wi-Fi jog stopped the machine (0.7 line, joins your router). Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network. | [esp32-pinout-v0.7.4.svg](pinout/esp32-pinout-v0.7.4.svg) |
| **v0.7.3** | Fix for the restart loop with Wi-Fi. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network. | [esp32-pinout-v0.7.3.svg](pinout/esp32-pinout-v0.7.3.svg) |
| **v0.7.2** | Fixed status page address. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network. | [esp32-pinout-v0.7.2.svg](pinout/esp32-pinout-v0.7.2.svg) |
| **v0.7.1** | Open setup network, switched off once on your Wi-Fi. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network. | [esp32-pinout-v0.7.1.svg](pinout/esp32-pinout-v0.7.1.svg) |
| **v0.7.0** | First Wi-Fi version (joins your router). Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network. | [esp32-pinout-v0.7.0.svg](pinout/esp32-pinout-v0.7.0.svg) |
| **v0.6.0** | 4 axes X Y Z A, 4 inputs, 4 outputs, spindle / laser PWM on GPIO33, MPG, homing, probing. Current pin map. | [esp32-pinout-v0.6.0.svg](pinout/esp32-pinout-v0.6.0.svg) |
| **v0.5.0** | Motors only: up to 6 STEP/DIR pairs (NUM_MOTORS in the sketch), ENABLE, LED. No inputs or outputs. | [esp32-pinout-v0.5.0.svg](pinout/esp32-pinout-v0.5.0.svg) |
| **v0.4.2** | Motors only, same pins as 0.5.0. | [esp32-pinout-v0.4.2.svg](pinout/esp32-pinout-v0.4.2.svg) |
| **v0.4.1** | Motors only, same pins as 0.5.0. | [esp32-pinout-v0.4.1.svg](pinout/esp32-pinout-v0.4.1.svg) |
| **v0.4.0** | Motors only, same pins as 0.5.0. | [esp32-pinout-v0.4.0.svg](pinout/esp32-pinout-v0.4.0.svg) |
| **v0.3.0** | Motors only, same pins as 0.5.0. | [esp32-pinout-v0.3.0.svg](pinout/esp32-pinout-v0.3.0.svg) |

## v0.9.1

Preview, fix: Wi-Fi jog stopped the machine. Same pins as 0.6.0.

![ESP32 Motion v0.9.1 pin map](pinout/esp32-pinout-v0.9.1.svg)

## v0.9.0

Preview: several machines and Mach3 on one network, pairing. Same pins as 0.6.0 (the BOOT button, GPIO0, confirms pairing).

![ESP32 Motion v0.9.0 pin map](pinout/esp32-pinout-v0.9.0.svg)

## v0.8.0

USB + simple Wi-Fi (ad hoc: the PC joins the ESP32 network). Same pins as 0.6.0.

![ESP32 Motion v0.8.0 pin map](pinout/esp32-pinout-v0.8.0.svg)

## v0.7.4

Fix: Wi-Fi jog stopped the machine (0.7 line, joins your router). Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network.

![ESP32 Motion v0.7.4 pin map](pinout/esp32-pinout-v0.7.4.svg)

## v0.7.3

Fix for the restart loop with Wi-Fi. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network.

![ESP32 Motion v0.7.3 pin map](pinout/esp32-pinout-v0.7.3.svg)

## v0.7.2

Fixed status page address. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network.

![ESP32 Motion v0.7.2 pin map](pinout/esp32-pinout-v0.7.2.svg)

## v0.7.1

Open setup network, switched off once on your Wi-Fi. Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network.

![ESP32 Motion v0.7.1 pin map](pinout/esp32-pinout-v0.7.1.svg)

## v0.7.0

First Wi-Fi version (joins your router). Same pins as 0.6.0, plus the BOOT button (GPIO0) to forget the Wi-Fi network.

![ESP32 Motion v0.7.0 pin map](pinout/esp32-pinout-v0.7.0.svg)

## v0.6.0

4 axes X Y Z A, 4 inputs, 4 outputs, spindle / laser PWM on GPIO33, MPG, homing, probing. Current pin map.

![ESP32 Motion v0.6.0 pin map](pinout/esp32-pinout-v0.6.0.svg)

## v0.5.0

Motors only: up to 6 STEP/DIR pairs (NUM_MOTORS in the sketch), ENABLE, LED. No inputs or outputs.

![ESP32 Motion v0.5.0 pin map](pinout/esp32-pinout-v0.5.0.svg)

## v0.4.2

Motors only, same pins as 0.5.0.

![ESP32 Motion v0.4.2 pin map](pinout/esp32-pinout-v0.4.2.svg)

## v0.4.1

Motors only, same pins as 0.5.0.

![ESP32 Motion v0.4.1 pin map](pinout/esp32-pinout-v0.4.1.svg)

## v0.4.0

Motors only, same pins as 0.5.0.

![ESP32 Motion v0.4.0 pin map](pinout/esp32-pinout-v0.4.0.svg)

## v0.3.0

Motors only, same pins as 0.5.0.

![ESP32 Motion v0.3.0 pin map](pinout/esp32-pinout-v0.3.0.svg)

