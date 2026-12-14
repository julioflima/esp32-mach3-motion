# Changelog

Always use the DLL and the firmware **from the same version**.

## v0.9.1 - 2026-12-14 (preview)
Firmware only.
- **Fix: over Wi-Fi, jogging or any move stopped the machine** (same fix as 0.8.1): the communication runs in its own task on core 0, the pulse interrupt has core 1 alone.

## v0.9.0 - 2026-12-13 (preview)
**Advanced Wi-Fi: several machines and Mach3 on one network.** The simple ad hoc Wi-Fi version is v0.8.0.
**New DLL: install the DLL and flash the firmware of this version.**
- **Pairing between Mach3 and ESP32**, for several machines on one network. Boards are named `ESP32-Motion-XXXX` (end of the board MAC); each Mach3 gets an ID `<PC name>-XXXX` (end of the PC MAC, `MachId`) and a display name (`MachName`). Pair on the board page (confirmed with the BOOT button of that board within 30 s) or by connecting that Mach3 by USB once (`PairOnUsb=1`). Kept after power off. A paired board accepts only its Mach3 over Wi-Fi.
- Pairing can change while the machine runs; if the Mach3 driving it loses the pairing, the machine stops (E-stop, new message).
- Wi-Fi selection: the paired board; else the only free unpaired board; several candidates -> no automatic connection and a message listing them; `Port=WIFI:<board id>` picks one.
- **New board page with two tabs**: *Wi-Fi* (first while the board has no network) and *Machines* (every board on the network; open one to pair, unpair or rename it, also another board). First setup: Wi-Fi -> pair with a Mach3 -> done, with the phone kept connected. The page is built into the firmware (`web_page.h`).
- Machine name setting (`http://<name>.local`), changeable without restart.
- Protocol: `HELLO` carries the Mach3 ID, name and profile; new `PAIR` (USB only) and `INFO` frames; `EPIO_DENIED` and `EPIO_PAIR_CHANGED` flags; longer discovery reply; HTTP API `/api/state`, `/api/pair`, `/api/name`, `/api/wifi`.
- BOOT 3 s at power on also clears the pairing and the machine name.
- `PLUGIN_NAME` now carries only `0.MINOR` (`ESP32-Motion-v0.8`).
- **Captive portal on the setup network**: after joining `ESP32-Motion-XXXX` the phone opens the setup page by itself. Before, phones that saw "no internet" sent http://192.168.4.1 to mobile data and the page stayed blank.

## v0.7.3 - 2026-12-11
- **Fix: ESP32 restarting in a loop with Wi-Fi (0.7.0-0.7.2).** The 200 kHz pulse interrupt shared CPU core 0 with Wi-Fi and tripped the interrupt watchdog. The pulse interrupt now runs on core 1; Wi-Fi keeps core 0.
- Safety net: after a crash, watchdog or power-dip restart the ESP32 starts without Wi-Fi (USB only), so it can never restart in a loop; power it off and on to try Wi-Fi again.
- Wi-Fi transmit power 15 dBm (lower current peaks on weak USB supplies).

## v0.7.2 - 2026-12-11
- Fixed address for the status page: **http://esp32-motion.local** (was `esp32-motion-XXXX.local`).
- README: the download step shows where each file is inside the ZIP.

## v0.7.1 - 2026-12-11
- Wi-Fi setup network `ESP32-Motion-XXXX` is now **open (no password)** for the first setup, and is **switched off as soon as the ESP32 joins your Wi-Fi**. It opens again only if your network is unreachable for 20 s. `AP_PASS` can still set a password.
- The compiled DLL and firmware are also kept in the `bin/` folder of the repository.

## v0.7.0 - 2026-12-11
- **Wi-Fi link, together with USB.** The same protocol over TCP port 5150; the plugin finds the ESP32 with a UDP broadcast (port 5151). `Port=AUTO` tries USB first, then Wi-Fi; new values `Port=WIFI` and `Port=TCP:<address>`.
- **Setup page**: with no network saved the ESP32 opens `ESP32-Motion-XXXX` (password `esp32motion`); http://192.168.4.1 saves your Wi-Fi. Status page at `http://esp32-motion.local`. Hold BOOT 3 s at power on to forget the network.
- **Safety**: only one link drives the machine; the other can take over only while the motors are disabled or in E-stop. Over Wi-Fi the watchdog and the ack timeout are 400 ms.
- New `.ini` keys `WifiBufferMs` (250) and `WifiJogBufferMs` (150).
- `#define WIFI_ENABLE 0` builds the firmware without Wi-Fi.
- Compatible with the v0.6.0 protocol over USB. **Update the DLL and the firmware together.**

## v0.6.0 - 2026-12-11
Everything the common Mach3 USB 4-axis boards do, on an ESP32, plus a faster and safer motion path. **Update the DLL and the firmware together.**

- **4 axes X Y Z A** by default (`NUM_MOTORS 4`, `Motors=4`).
- **Inputs IN1-IN4** (GPIO 34/35/36/39), sampled every 5 us with a digital filter (`InputFilterUs`), mapped to Mach3 *Ports and Pins* on port 1 pins 1-4.
- **E-stop input and limits handled inside the ESP32 interrupt**: E-stop while active; a limit edge while moving stops at once; jogging off an active switch is allowed.
- **Outputs OUT1-OUT4** (GPIO 13/21/22/32) from Mach3 output signals on port 1 pins 1-4; switched off inside the interrupt on E-stop.
- **Spindle speed PWM** on GPIO33 for a 0-10 V converter (`SpindlePwmHz`), from the Mach3 spindle speed.
- **MPG handwheel** on GPIO 4/5 with the hardware quadrature counter, fed to Mach3 encoder inputs (port 1 pins 10/11).
- **Homing with switches**: seek, stop, slow back-off, position latched by the interrupt where the switch opens.
- **Probing (G31)**: position latched by the interrupt at the touch; the rest of the move is discarded.
- **Faster than before**: pulse interrupt at 200 kHz on its own CPU core (up to ~99 kHz per axis, 5 us pulses); a pump thread feeds the ESP32 every 2 ms, so only 80 ms of motion is queued (`BufferMs`, `JogBufferMs`) and Feed Hold/Stop react quickly; configurable slice length (`SliceMs` 1/2/4 ms) and `MaxStepRate`.
- New protocol frames `IOCFG`, `OUTPUTS`, `PROBE`, `HOME`, `IO_STATUS` (older peers ignore them).
- Full documentation in `docs/` with diagrams and the ESP32 pin map.

## v0.5.0 - 2026-12-11
- **Project standard: English only, plain ASCII.** Messages, configuration dialog, `.ini` keys, test tool, code comments, README and CHANGELOG are in English with no accents or other non-ASCII characters. A new `standards` build step fails if any file breaks the rule.
- The Portuguese language option was removed; all messages come from the English catalog in `plugin/Messages.h`.
- New `.ini` keys: `Port`, `LastPort`, `Baud`, `Motors`, `Motor1Axis` ... `Motor6Axis`, `EnableInverted` (replacing the old Portuguese keys; an old `.ini` falls back to the defaults: `Port=AUTO`, 2 motors).
- Release file renamed: `Esp32Motion-firmware-full.bin` (full image, flash at `0x0`).
- The build also checks that the firmware copies of the shared headers are up to date.
- Firmware logic unchanged since v0.3.0 (protocol compatible); only comments were translated.

## v0.4.2 - 2026-12-11
- Global message catalog (`plugin/Messages.h`), ASCII only.
- New tool `tools/esp32_test.py` to test the ESP32 without Mach3 (AUTO detection, ramp, final position check).

## v0.4.1 - 2026-12-11
- Fixed: messages containing parentheses closed the G-code comment early on the status bar.

## v0.4.0 - 2026-12-11
- **Automatic ESP32 detection:** with `Port=AUTO` (default) the plugin probes the COM ports in the background (Mach3 never freezes), sends a HELLO and keeps the port that answers as an ESP32. The port found is saved and tried first next time.
- Cable unplugged and plugged back in: the plugin closes the port and searches for the ESP32 again by itself (press RESET to leave E-stop).

## v0.3.0 - 2026-12-11
- **Communication safety:** 150 ms watchdog inside the ESP32 interrupt; numbered motion packets (a missing one -> E-stop); the PC requires an acknowledge within 150 ms; no STEP/DIR edges after a failure; ENABLE switched off inside the interrupt; E-stop latched until RESET.
- STEP/DIR/ENABLE level inversion only applied while the motors are disabled.
- **Independent jog per axis:** several arrow keys at once (diagonal); releasing one arrow stops only that motor; reversal with a ramp.
- **N motors (1 to 6):** `NUM_MOTORS` in the firmware, `Motors=` and `MotorNAxis=` in `Esp32Motion.ini`.
- Protocol resynchronizes after a corrupted byte.

## v0.1 - 2026-12-11
- First version: 2 motors, Mach3 EX_VMS external motion mode, serial protocol with CRC, 100 kHz DDA pulse generator.
