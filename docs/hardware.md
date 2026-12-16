# Hardware

[Back to the README](../README.md)

The controller is an **ESP32 DevKit (ESP32-WROOM-32, 30 or 38 pins)** plus a few interface parts, the same kind the commercial Mach3 USB boards use: optocouplers for inputs and outputs, a 5 V buffer for STEP/DIR and a PWM-to-0-10 V converter for the spindle.

## Pin map

![ESP32 pin map](esp32-pinout.svg)

| Function | GPIO | Notes |
|---|---|---|
| X STEP / DIR | 25 / 26 | motor 1 |
| Y STEP / DIR | 18 / 19 | motor 2 |
| Z STEP / DIR | 27 / 14 | motor 3 |
| A STEP / DIR | 16 / 17 | motor 4 (not available on WROVER modules, which use 16/17 for PSRAM) |
| ENABLE | 23 | shared by all drivers, active low by default (`EnableInverted=1`) |
| IN1 / IN2 / IN3 / IN4 | 34 / 35 / 36 / 39 | input-only pins, **no internal pull-up**: the input circuit provides it |
| OUT1 / OUT2 / OUT3 / OUT4 | 13 / 21 / 22 / 32 | high = output on |
| Spindle / laser PWM | 33 | to a PWM-to-0-10 V converter (spindle) or straight to the laser driver PWM input |
| MPG A / B | 4 / 5 | internal pull-ups, **3.3 V signals only** |
| Status LED | 2 | on = enabled, blinking = E-stop |
| USB serial | 1 / 3 | link with the PC - do not use |
| Laser mode jumper | 15 | jumper to 3V3 = laser mode (Z up = laser off, Z down = on); leave open for a spindle. Read at power on |
| Free | 12 (and 0 on 38-pin boards) | boot strapping pins: GPIO12 must be low at power-up, GPIO0 high |

GPIO 6-11 belong to the internal flash and are never used.

## Block diagram

```mermaid
flowchart LR
  PC["PC with Mach3"] -- USB --> ESP["ESP32 DevKit"]
  ESP -- "STEP/DIR/EN 3.3 V" --> BUF["74HCT245<br/>buffer to 5 V"] --> DRV["Stepper drivers<br/>X Y Z A"]
  SW["Switches and sensors<br/>24 V side"] --> OPI["PC817 optocouplers<br/>IN1-IN4"] --> ESP
  ESP --> OPO["PC817 + ULN2003<br/>OUT1-OUT4"] --> REL["Relays, valves<br/>24 V side"]
  ESP -- "PWM 3.3 V" --> CONV["PWM to 0-10 V<br/>converter"] --> VFD["Spindle VFD<br/>AVI / ACM"]
  MPG["MPG handwheel"] -- "A/B 3.3 V" --> ESP
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class PC pc
  class ESP esp
  class BUF,OPI,OPO,CONV buf
  class DRV,REL,VFD out
  class SW,MPG inp
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

## Three separate grounds

Keep three electrical "worlds" apart, as the commercial Mach3 USB boards do; only the optocouplers and the isolated converter cross between them:

| Ground | Side | Connects to |
|---|---|---|
| **GND** (logic) | ESP32, USB, 74HCT245 | PC USB ground, driver signal common if the drivers are not isolated |
| **DCM** (24 V I/O) | switches, sensors, relays | the 24 V supply of the inputs and outputs |
| **ACM** (spindle analog) | 0-10 V converter output | the VFD ACM terminal |

Never tie DCM or ACM to the ESP32 GND: noise from relays, motors and the VFD would reach the microcontroller and the USB link.

## Interface circuits

### STEP / DIR / ENABLE (to the drivers)

Most drivers (TB6600, DM542, DM556...) have optocoupled inputs that want 5 V and 10-15 mA. The ESP32 gives 3.3 V and a few mA, so use a **74HCT245** (HCT accepts 3.3 V inputs) powered at 5 V:

```mermaid
flowchart LR
  G["ESP32 GPIO<br/>(STEP, DIR, EN)"] --> H["74HCT245 input<br/>VCC = 5 V, DIR = 5 V, OE = GND"]
  H --> O["74HCT245 output"]
  P5["+5 V"] --> DP["Driver PUL+ / DIR+ / ENA+"]
  O --> DM["Driver PUL- / DIR- / ENA-"]
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class G esp
  class H,O buf
  class P5 pwr
  class DP,DM out
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

This is the *common anode* wiring: the driver optocoupler turns on when the buffer output is **low**. The firmware idles low and pulses high, so tick **Low Active** for Step and Dir in Mach3 *Ports and Pins > Motor Outputs* (the plugin sends that inversion to the ESP32). With *common cathode* wiring (PUL- to GND, PUL+ to the buffer) leave it unticked.

Pulse timing: STEP pulse 5 us, DIR set at least 5 us before the first step after a direction change. If a driver needs longer pulses, build the firmware with `TICK_HZ 100000` (10 us pulses, up to ~49 kHz).

### Inputs IN1-IN4 (switches, sensors, E-stop, probe)

Same principle as the board: a switch closes the input to **DCM**, an optocoupler (PC817 or EL357N) carries it to the ESP32.

| Part | Value | Where |
|---|---|---|
| R1 | 2.2 kOhm (24 V) or 1 kOhm (12 V) | from +24 V to the optocoupler LED anode |
| Optocoupler LED cathode | - | to the INx terminal; the switch goes between INx and DCM |
| R2 (pull-up) | 10 kOhm | from 3.3 V to the GPIO; **required**, GPIO34-39 have no internal pull-ups |
| Optocoupler transistor | collector to the GPIO, emitter to ESP32 GND | |
| C (optional) | 1-10 nF | GPIO to GND, extra noise filter |

```mermaid
flowchart LR
  V24["+24 V"] --> R1["R1 2.2k"] --> LED["PC817 LED"] --> IN["INx terminal"] --> S["switch / NPN sensor"] --> DCM["DCM"]
  V33["+3.3 V"] --> R2["R2 10k"] --> GP["ESP32 GPIO34-39"]
  GP --> CE["PC817 transistor<br/>collector -> emitter"] --> GND["ESP32 GND"]
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class V24,V33 pwr
  class R1,R2,LED,CE buf
  class IN,S inp
  class GP esp
  class DCM,GND gnd
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

The GPIO reads **low** when the switch is closed; the firmware treats that as *input on*. Normally closed switches (recommended for limits and E-stop) are handled by ticking **Active Low** for that signal in Mach3. NPN inductive sensors connect like a switch (output to INx, 0 V to DCM).

The firmware filters every input (default: a change must last 30 us, `InputFilterUs` in the `.ini`).

### Outputs OUT1-OUT4 (relays, spindle on, coolant)

The GPIO is high when the output is on. Two ways to connect it:

**Option 1 - relay module (simplest).** A 4-channel optocoupled relay module, jumper set to *high-level trigger*, inputs IN1-IN4 of the module to GPIO 13/21/22/32, module logic VCC to the ESP32 5 V, relay coils from their own supply (JD-VCC). The relay contacts switch the VFD run input, the coolant pump contactor, etc.

**Option 2 - isolated open-collector output.**

| Part | Value | Where |
|---|---|---|
| R3 | 1 kOhm | from the GPIO to the PC817 LED anode; LED cathode to ESP32 GND |
| PC817 transistor | collector to the OUTx terminal, emitter to DCM | sinks up to ~30 mA |
| Load | relay coil <= 30 mA at 24 V | between +24 V and OUTx, with a 1N4007 flyback diode across the coil |

```mermaid
flowchart LR
  GP["ESP32 GPIO"] --> R3["R3 1k"] --> LED["PC817 LED"] --> G["ESP32 GND"]
  V24["+24 V"] --> COIL["relay coil<br/>(+ 1N4007)"] --> OUT["OUTx terminal"] --> CE["PC817 transistor<br/>collector -> emitter"] --> DCM["DCM"]
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class GP esp
  class R3,LED,CE buf
  class V24 pwr
  class COIL,OUT out
  class G,DCM gnd
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

For loads above 30 mA, let the optocoupler drive a ULN2003 channel or a logic-level MOSFET on the 24 V side. All outputs are switched off inside the pulse interrupt on any E-stop.

### Spindle speed (0-10 V) - the AVI / ACM terminals

On the usual Mach3 USB boards the spindle speed comes out of two terminals: **AVI** (0-10 V) and **ACM** (its ground). The ESP32 cannot output 0-10 V, so it gives a PWM on **GPIO33** and a small converter module turns it into 0-10 V. The **converter output is your AVI** and the **converter ground is your ACM**:

```mermaid
flowchart LR
  G33["ESP32 GPIO33<br/>PWM 3.3 V"] --> IN["converter<br/>PWM input"]
  GND["ESP32 GND"] --> INGND["converter<br/>input ground"]
  P24["+12..24 V"] --> PWR["converter<br/>power"]
  OUT["converter output<br/>0-10 V = AVI"] --> VAVI["VFD analog input<br/>(AVI / VI / FIV)"]
  OGND["converter output ground<br/>= ACM"] --> VACM["VFD analog common<br/>(ACM / GND / FC)"]
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class G33 esp
  class IN,PWR,OUT buf
  class P24 pwr
  class VAVI out
  class GND,INGND,OGND,VACM gnd
  linkStyle default stroke:#f59e0b,stroke-width:2px
```


GPIO33 gives a 3.3 V PWM (default 1 kHz, `SpindlePwmHz`). Use a **PWM-to-0-10 V converter module** (the common ones accept 3.3-24 V PWM at 1-3 kHz and are powered from 12-24 V; prefer an isolated one). Converter output to the VFD **AVI**, converter ground to **ACM**. Set the VFD to take its frequency from the analog input; Mach3 scales the speed (see [Mach3 setup](mach3-setup.md#spindle)).

### Laser power (PWM)

For a laser, **GPIO33 drives the laser power directly**: no 0-10 V converter. The duty cycle follows the Mach3 spindle speed: `S` = 0 to max -> 0 to 100 %, and it is 0 % whenever the spindle is off (M5) or in E-stop.

```mermaid
flowchart LR
  G33["ESP32 GPIO33<br/>PWM 3.3 V"] --> L["laser driver<br/>PWM / TTL input"]
  GND["ESP32 GND"] --- LG["laser driver<br/>GND"]
  O1["OUT1 (M3)"] -. "optional: laser enable" .-> EN["laser driver<br/>enable / gate"]
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class G33,O1 esp
  class L,EN out
  class GND,LG gnd
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

| Laser driver input | Connection |
|---|---|
| PWM / TTL / "PWM+" | GPIO33. Most diode-laser and CO2 supplies accept a 3.3 V high level. If yours needs 5 V, put a 5 V buffer in between (one gate of a 74HCT125 or a second 74HCT245 powered at 5 V). |
| GND / "PWM-" | ESP32 GND |
| Enable / gate (if any) | an output (e.g. OUT1 = M3) through its relay or optocoupler, so the laser can fire only while M3 is on |

- **Frequency**: `SpindlePwmHz` in the `.ini`, 50 to 20000 Hz (10-bit resolution at any frequency). Diode lasers often use 1-5 kHz, CO2 supplies 1-20 kHz: follow the laser manual.
- **Safety**: in E-stop the ESP32 switches ENABLE and the outputs off at once and sets the PWM to 0 within a few milliseconds. Always keep the laser's own interlock / emergency switch.

#### Laser on/off from the Z axis (laser mode jumper)

Mach3 was made for spindles: it does not switch the laser off for the travel moves between cuts. A common fix is a "Z gate": the G-code lifts Z a little before each travel move and lowers it before each cut, and the laser is allowed only while Z is down. ESP32 Motion does this inside the firmware, so no external circuit is needed.

- **Turn it on**: put a jumper from **GPIO15 to 3V3** and power the ESP32 on (it is read at power on). Without the jumper the board works as before.
- **The rule**: a Z step **up** switches the laser off; a Z step **down** (even a single step, 0.001) lets it on. The laser power is still the Mach3 `S` value and needs **M3**: with M5, in E-stop or with the motors disabled the laser stays off.
- **At power on and after an E-stop** the laser starts **off**, until the first Z step down.
- It switches at the exact Z step, inside the pulse interrupt, so it is in step with the motion (no 80 ms lead).
- Z must be on the **Z connector** (motor 3: GPIO27 STEP, GPIO14 DIR), and Z+ must be up (the Mach3 standard).
- The board status page (Wi-Fi) shows `Laser mode (jumper GPIO15): on - Z down, laser allowed` / `on - Z up, laser off`.


### MPG handwheel

Encoder A to GPIO4, B to GPIO5, common to ESP32 GND. Internal pull-ups are enabled.

**The ESP32 is not 5 V tolerant.** Many handwheels have 5 V push-pull outputs: add a divider on each line (10 kOhm in series, 20 kOhm to GND) or power the handwheel at 3.3 V if it allows it. Open-collector handwheels can be wired directly.

## Power

- The ESP32 DevKit is powered from the PC USB (or 5 V on VIN). It draws under 150 mA.
- The 74HCT245 needs 5 V: take it from VIN/5V of the DevKit (USB 5 V) or a separate 5 V regulator.
- 24 V for inputs and outputs comes from the machine supply (DCM is its 0 V).
- Keep the USB cable short, away from motor and VFD cables; a ferrite on the USB cable helps.
