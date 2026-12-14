# Wi-Fi link (ad hoc)

The ESP32 can talk to Mach3 over **Wi-Fi as well as USB**. In version 0.8 the Wi-Fi is as simple as possible: **the ESP32 creates its own Wi-Fi network and the PC joins it** (ad hoc). No router, no setup page, nothing to type into the board. Nothing changes in the motion, I/O, homing or probing: the same protocol frames travel over a TCP connection instead of the serial port.

Several machines on one network, joining a router and pairing each Mach3 with its machine are in the **v0.9 preview** line (branch `v0.9`).

```mermaid
flowchart LR
  PC["PC with Mach3<br/>Esp32Motion.dll"]
  ESP["ESP32<br/>network ESP32-Motion-XXXX<br/>192.168.4.1"]
  PC -- "USB cable (preferred)" --> ESP
  PC -. "Wi-Fi: PC joins the ESP32 network<br/>TCP 5150" .-> ESP
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  class PC pc
  class ESP esp
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

## 1. Join the ESP32 network with the PC

1. Power the ESP32. It creates the Wi-Fi network **`ESP32-Motion-XXXX`** (XXXX = the end of the board MAC, fixed for each board), password **`esp32motion`**.
2. On the Windows PC: click the Wi-Fi icon, choose `ESP32-Motion-XXXX`, type the password, **Connect**. Windows says "No internet": that is expected.
3. Optional check: open **http://192.168.4.1** in a browser on the PC. The status page shows the firmware, how many devices are connected to the ESP32 network, whether Mach3 is connected over Wi-Fi, which link drives the machine and the motor state.

The PC can use Ethernet for the internet at the same time. While joined to the ESP32 network, its Wi-Fi has no internet.

## 2. Connect Mach3

In `Esp32Motion.ini` (Mach3 `PlugIns` folder):

| `Port=` | What the plugin does |
|---|---|
| `AUTO` (default) | Last port used, then every COM port, then a Wi-Fi search, then `192.168.4.1`. USB wins when both work. |
| `WIFI` | Wi-Fi only: search, then `192.168.4.1`. |
| `TCP:192.168.4.1` | That address only. |
| `COM5` | That COM port only. |

Press **RESET** in Mach3. The status line shows `ESP32: connected on TCP:192.168.4.1 - 4 motors`.

The first time, Windows may ask to allow Mach3 through the firewall: allow it (the search uses a UDP broadcast). If you skip it, the direct `192.168.4.1` attempt still works.

## 3. Safety over Wi-Fi

Wi-Fi is less predictable than a cable: a packet can be delayed 50-200 ms now and then. The link therefore uses larger margins, with the same safety rules as USB:

| | USB | Wi-Fi |
|---|---|---|
| ESP32 watchdog (no frame -> E-stop) | 150 ms | 400 ms |
| Plugin ack timeout (MOVE not confirmed -> E-stop) | 150 ms | 400 ms |
| Motion queued ahead during G-code (`BufferMs` / `WifiBufferMs`) | 80 ms | 250 ms |
| Motion queued ahead while jogging (`JogBufferMs` / `WifiJogBufferMs`) | 40 ms | 150 ms |

- Feed Hold, Stop and releasing a jog key act after the queued motion, so over Wi-Fi they react a little later (about 250 ms / 150 ms). The E-stop input and the limit switches are not affected: they act inside the ESP32 interrupt.
- **Only one link drives the machine.** The other link can take over only while the motors are disabled or in E-stop.
- If Wi-Fi drops while the machine runs, the watchdog stops it within 400 ms (E-stop, press RESET when the link is back).
- The ESP32 network has a password (`esp32motion`) and accepts at most 2 devices. Change `AP_PASS` in the sketch to use your own password (8+ characters).

## 4. Tips

- Keep the PC within a few meters of the machine, with nothing metal in between.
- If Wi-Fi E-stops happen during jobs, raise `WifiBufferMs` (for example 400) or use the USB cable for long jobs.
- Building without Wi-Fi: set `#define WIFI_ENABLE 0` at the top of the sketch.

## 5. Technical notes

- Network: access point `ESP32-Motion-XXXX`, WPA2, channel 6, ESP32 at **192.168.4.1**, the PC gets 192.168.4.2+ by DHCP.
- TCP port **5150**: the same frames as USB (see [protocol.md](protocol.md)), one client at a time, `TCP_NODELAY` on both ends, Wi-Fi power save off.
- UDP port **5151**: the plugin broadcasts `ESP32MOTION?`; the ESP32 answers `ESP32MOTION ESP32-Motion-XXXX <firmware version>`.
- The link that sent the last accepted `HELLO` is the active one; the watchdog length follows it.
- The pulse interrupt runs alone on CPU core 1; Wi-Fi and the communication run on core 0, so neither delays the other. Wi-Fi transmits at 15 dBm to keep current peaks low.
- If the ESP32 restarted because of a crash, a watchdog or a power dip, it starts the next time **without Wi-Fi** (USB only), so it cannot restart in a loop. Power it off and on to try Wi-Fi again. A weak USB port or a long thin cable can cause power dips when Wi-Fi starts: use a good cable or a 5 V supply; a 470-1000 uF capacitor between 5 V and GND helps.
