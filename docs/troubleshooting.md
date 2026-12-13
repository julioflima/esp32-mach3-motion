# Troubleshooting

[Back to the README](../README.md)

## Messages

| Message | Cause | What to do |
|---|---|---|
| `ESP32: not found on USB or Wi-Fi - check the USB cable and driver, or join the ESP32-Motion network with the PC` | no port answered | check the cable; install the CP2102 or CH340 driver; close the Arduino Serial Monitor; for Wi-Fi join `ESP32-Motion-XXXX` ([wifi.md](wifi.md)) |
| `ESP32: not found on Wi-Fi - join the ESP32-Motion-XXXX network with the PC (password esp32motion)` | `Port=WIFI` and no answer | the PC Wi-Fi must be joined to `ESP32-Motion-XXXX`; check that the ESP32 is powered (its network is visible); open http://192.168.4.1 to test |
| `ESP32: no communication - check the USB cable or the Wi-Fi signal` | no status for 300 ms (USB) / 800 ms (Wi-Fi) | cable, USB port, hub; the plugin searches again by itself after 2 s |
| `ESP32: motion packet not acknowledged - E-stop` | a MOVE without answer for 150 ms | USB link unreliable: other cable or port, no hub, ferrite, keep it away from motor cables |
| `ESP32: motion packet lost - press RESET` | the ESP32 saw a sequence gap | same as above |
| `ESP32: watchdog, PC stopped communicating - press RESET` | the PC was silent for 150 ms | PC overloaded or USB suspend: disable USB selective suspend, close other programs |
| `ESP32: E-stop input pressed - release it, then press RESET` | the EStop input is active | release the button; check Active Low for an NC button |
| `ESP32: limit switch hit - press RESET and jog off the switch` | a limit became active while moving | RESET, then jog away from the switch |
| `ESP32: X axis homing failed - check the home switch and wiring` | E-stop during homing, switch never seen, or homing could not start | check the switch with the Diagnostics LEDs; Home Neg direction |
| `ESP32: no probe input - set Probe on port 1, pin 1-4 in Ports and Pins` | G31 without a Probe signal | assign Probe |
| `ESP32: firmware without I/O support - update the ESP32 firmware` | old firmware with a new plugin | flash the firmware of the same version |
| `ESP32: has N motor(s), using N [Motors=M in .ini]` | the firmware has fewer motors than `Motors=` | informational |

## The ESP32 restarts in a loop

Open the Arduino *Serial Monitor* at 921600 baud and read the first line of the crash report.

- `Interrupt wdt timeout on CPU0` / `Core 0 was running in ISR context`: firmware 0.7.0-0.7.2 (pulse interrupt and Wi-Fi on the same core). **Flash 0.7.3 or newer.**
- `Brownout detector was triggered`: the supply voltage drops when Wi-Fi starts. Use a short good USB cable or a 5 V supply, and add a 470-1000 uF capacitor between 5 V and GND.
- Since 0.7.3 the ESP32 starts **without Wi-Fi** after such a restart, so it keeps working over USB. Power it off and on to try Wi-Fi again.

## A motor misbehaves (vibrates, loses steps, goes the wrong way)

Work through it from the ESP32 to the motor:

1. **Wrong direction** - tick or untick *Dir Low Active* for that axis (Ports and Pins > Motor Outputs) and press RESET.
2. **Vibrates or loses steps at every speed** - check the STEP polarity: with common-anode wiring (PUL+ to 5 V) tick *Step Low Active*. A wrong polarity gives pulses that are almost always "on".
3. **Signal level** - many drivers need 5 V and 10-15 mA on PUL/DIR; the ESP32 gives 3.3 V and a few mA. Use the 74HCT245 buffer of the [hardware guide](hardware.md#step--dir--enable-to-the-drivers).
4. **Pulse width** - the firmware gives 5 us STEP pulses. Some drivers (or long cables with slow optocouplers) need 10 us or more: build the firmware with `TICK_HZ 100000`.
5. **Ground** - the driver signal common must be tied to the 5 V buffer ground; DCM and ACM must stay separate.
6. **Too fast or too hard** - stalls at high speed or during acceleration: lower velocity and acceleration in Motor Tuning, check microstepping and steps per unit, check driver current and supply voltage.
7. **Stutter in G-code but smooth jog** - Mach3 could not keep up: raise `BufferMs` to 150-300, close other programs, disable power saving.
8. **Electrical noise** - random moves, CRC errors: shielded motor cables, ferrite on USB, keep signal and power cables apart.

To test the ESP32 and the drivers without Mach3, use `tools/esp32_test.py` (see [development](development.md)): it moves the motors by an exact number of steps and checks the position the ESP32 reports.
