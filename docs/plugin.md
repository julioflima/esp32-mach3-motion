# Mach3 plugin

[Back to the README](../README.md)

Source: `plugin/` (C++, 32-bit Windows DLL, built with MSVC and CMake).

| File | Role |
|---|---|
| `Esp32Motion.cpp` | Mach3 entry points, motion path, jog, I/O bridge, homing, probing, auto detection |
| `SerialLink.cpp/.h` | COM port, serial thread, flow control, port probing |
| `Messages.h` | every text the user sees (English, ASCII) |
| `CMakeLists.txt` | build (static runtime: no Visual C++ redistributable needed) |

## Threads

```mermaid
flowchart LR
  subgraph Mach3
    UPD["Update() ~10 Hz<br/>DROs, inputs, outputs, link checks,<br/>homing and probing sequences"]
    CALLS["JogOn / JogOff / Home / Probe /<br/>Reset / DoDwell / Purge"]
  end
  PUMP["Pump thread - every 2 ms<br/>Mach3 slices and jog slices<br/>into the send queue"]
  SER["Serial thread - ~1 ms<br/>MOVE packets with credit,<br/>status parsing, keep-alive"]
  SCAN["Scan thread<br/>COM port auto detection"]
  UPD --- LOCK{{"one re-entrant lock"}}
  CALLS --- LOCK
  PUMP --- LOCK
  PUMP --> Q[("send queue")] --> SER --> USB(("USB"))
  SCAN -.-> SER
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef dll fill:#7c3aed,stroke:#c4b5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef buf fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  classDef out fill:#15803d,stroke:#86efac,stroke-width:2px,color:#ffffff
  classDef inp fill:#c2410c,stroke:#fdba74,stroke-width:2px,color:#ffffff
  classDef pwr fill:#b91c1c,stroke:#fca5a5,stroke-width:2px,color:#ffffff
  classDef gnd fill:#334155,stroke:#cbd5e1,stroke-width:2px,color:#ffffff
  class UPD,CALLS pc
  class PUMP,SER,SCAN dll
  class LOCK pwr
  class Q buf
  class USB esp
  style Mach3 fill:#1e3a8a22,stroke:#3b82f6,stroke-width:2px
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

Mach3 calls `Update()` only about 10 times per second. Feeding the ESP32 from `Update()` would need half a second of motion queued ahead of the machine, and Feed Hold or Stop would react that late. The **pump thread** reads the Mach3 trajectory ring every 2 ms, so the queue ahead of the machine can be small (`BufferMs`, default 80 ms; `JogBufferMs`, 40 ms).

## Motion path (EX_VMS)

`InitControl` puts Mach3 in external motion mode: `ExternalType = EX_VMS`, `ExTime` = slice length, `ExternalPulseRates` = `MaxStepRate`. Mach3 then writes, for every slice, the steps of each axis in `MainPlanner->Movements[]`.

```mermaid
%%{init: {'theme':'base','themeVariables':{'primaryColor':'#7c3aed','primaryTextColor':'#ffffff','primaryBorderColor':'#c4b5fd','lineColor':'#f59e0b','actorBkg':'#0f766e','actorTextColor':'#ffffff','actorBorder':'#5eead4','signalColor':'#f59e0b','signalTextColor':'#f59e0b','noteBkgColor':'#fde68a','noteTextColor':'#1f2937','noteBorderColor':'#b45309','labelBoxBkgColor':'#1d4ed8','labelTextColor':'#ffffff','loopTextColor':'#f59e0b'}}}%%
sequenceDiagram
  participant M as Mach3 planner
  participant P as Pump thread
  participant S as Serial thread
  participant E as ESP32
  M->>P: Movements[TrajIndex] (double steps per axis)
  P->>P: add to the fraction, round, keep the remainder
  P->>S: queue slice (int16 per motor)
  S->>E: MOVE seq=n, up to the free space reported
  E-->>S: STATUS_REPLY (free, lastSeq=n, position)
  S->>S: ack seen: n in flight cleared
  Note over S,E: no ack within 150 ms then E-stop in Mach3
```

Fractions are accumulated per axis, so no step is ever lost to rounding. When the trajectory ring is empty and the ESP32 is idle, `ExternalStill = true` tells Mach3 the motion is complete.

## Jog

Each arrow key drives its own motor with its own trapezoidal profile (Motor Tuning velocity and acceleration, jog %, Shift = full speed): several keys at once give a diagonal; releasing a key decelerates only that motor; pressing the opposite direction decelerates, stops and reverses.

## I/O bridge

Every `Update()`:

- **Inputs**: the ESP32 reports the filtered levels; for every Mach3 input signal on port 1 pins 1-4, `Activated = level XOR Active Low`.
- **Input roles**: EStop and Limit signals on port 1 become the E-stop and limit masks; Active Low becomes the inversion mask. Sent to the ESP32 (`IOCFG`) at connect, on RESET and whenever Ports and Pins change (accepted while in E-stop).
- **Outputs**: for every Mach3 output signal on port 1 pins 1-4, `bit = Activated XOR Active Low`. Spindle duty = `Spindle.ratio` while the spindle runs (M3/M4). Sent on change and every 500 ms.
- **MPG**: the ESP32 count is turned into a running total (a reset of the ESP32 never causes a jump) and written to every Mach3 encoder whose A pin is port 1 pin 10.

## Homing and probing

```mermaid
%%{init: {'theme':'base','themeVariables':{'primaryColor':'#7c3aed','primaryTextColor':'#ffffff','primaryBorderColor':'#c4b5fd','lineColor':'#f59e0b','actorBkg':'#0f766e','actorTextColor':'#ffffff','actorBorder':'#5eead4','signalColor':'#f59e0b','signalTextColor':'#f59e0b','noteBkgColor':'#fde68a','noteTextColor':'#1f2937','noteBorderColor':'#b45309','labelBoxBkgColor':'#1d4ed8','labelTextColor':'#ffffff','loopTextColor':'#f59e0b'}}}%%
sequenceDiagram
  participant M as Mach3
  participant P as Plugin
  participant E as ESP32
  M->>P: Home(axis)
  P->>E: HOME motor, dir, input, rates from Homing/Limits
  E->>E: seek, stop on switch, back off, latch on release
  E-->>P: IO_STATUS homeState = DONE, homePos
  P->>E: SETPOS so that homePos = RefCounts
  P->>M: Referenced, Index, Homing done
  M->>P: Probe() (G31)
  P->>E: PROBE arm, input
  P->>M: DoExternalProbe = true
  M->>P: G31 move slices
  E->>E: probe edge: latch all positions, stop
  E-->>P: IO_STATUS PROBE_HIT, probePos
  P->>M: discard the rest of the move, DepthCount = probePos, Sync
```

## Auto detection

With `Port=AUTO` a background thread lists the COM ports from the registry (`HKLM\HARDWARE\DEVICEMAP\SERIALCOMM`), tries `LastPort` first, and on each port sends HELLO every 200 ms for 1.2 s. A port is accepted only if it answers with a STATUS_REPLY with a valid CRC, a motor count of 1-6 and the exact length for that count. If no COM port answers, it broadcasts `ESP32MOTION?` on UDP port 5151 and confirms each ESP32 that answers with a HELLO over TCP port 5150 ([wifi.md](wifi.md)). `Port=WIFI` skips the COM ports. The port found (`COM5` or `TCP:192.168.1.50`) is saved as `LastPort`. If the link is silent for 2 s the port is closed and the search starts again.

## Link supervision

| Condition | Action |
|---|---|
| no status for 300 ms | E-stop, `ESP32: no communication` |
| a MOVE not acknowledged for 150 ms | E-stop, `ESP32: motion packet not acknowledged` |
| the ESP32 reports E-stop | Mach3 E-stop with the reason (watchdog, lost packet, E-stop input, limit) |
| no status for 2 s | port closed, auto detection restarts |
| firmware without I/O while I/O is assigned | `ESP32: firmware without I/O support` |
