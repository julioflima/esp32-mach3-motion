# Changelog

Always use the DLL and the firmware **from the same version**.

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
