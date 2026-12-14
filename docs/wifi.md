# Wi-Fi link

The ESP32 can talk to Mach3 over **Wi-Fi as well as USB**. Both links stay active all the time: Mach3 uses USB when the cable is there and the ESP32 answers on it, and Wi-Fi when it is not. Nothing changes in the motion, I/O, homing or probing: the same protocol frames travel over a TCP connection instead of the serial port.

```mermaid
flowchart LR
  PC["PC with Mach3<br/>Esp32Motion.dll"]
  ESP["ESP32"]
  R(("Wi-Fi router"))
  PC -- "USB cable (preferred)" --> ESP
  PC -. "Wi-Fi: TCP 5150<br/>discovery UDP 5151" .-> R -.-> ESP
  classDef pc fill:#1d4ed8,stroke:#93c5fd,stroke-width:2px,color:#ffffff
  classDef esp fill:#0f766e,stroke:#5eead4,stroke-width:2px,color:#ffffff
  classDef net fill:#b45309,stroke:#fcd34d,stroke-width:2px,color:#ffffff
  class PC pc
  class ESP esp
  class R net
  linkStyle default stroke:#f59e0b,stroke-width:2px
```

## 1. Put the ESP32 on your network (once)

1. Power the ESP32. With no network saved it opens its own setup network **`ESP32-Motion-XXXX`**, **without a password** (it only exists for this first setup).
2. Join that network with a phone and open **http://192.168.4.1**.
3. Type the name (SSID) and password of your Wi-Fi and press **Save and restart**.
4. The ESP32 restarts and joins your network. The same page is then at **http://esp32-motion.local** (or the IP your router gave it): it shows the Wi-Fi signal, which link drives the machine and the motor state.

As soon as the ESP32 joins your Wi-Fi, **the setup network is switched off**: from then on the ESP32 is reached only through your network, protected by your Wi-Fi password. If your network cannot be reached for 20 s, the setup network opens again so you can fix it (the ESP32 keeps trying your network meanwhile) and closes again when it connects.
To forget the saved network: **hold the BOOT button for 3 s while powering on** (the LED blinks fast), or press **Forget network** on the page.

Wi-Fi settings are accepted only while the motors are disabled (Mach3 in E-stop), because saving restarts the ESP32.

## 2. Connect Mach3

In `Esp32Motion.ini` (Mach3 `PlugIns` folder):

| `Port=` | What the plugin does |
|---|---|
| `AUTO` (default) | Last port used, then every COM port, then a Wi-Fi search. USB wins when both work. |
| `WIFI` | Wi-Fi search only (UDP broadcast on the local network). |
| `WIFI:B2C3` | Wi-Fi, only the board with that ID. |
| `TCP:192.168.1.50` | That address only. A name also works: `TCP:esp32-motion.local`. |
| `COM5` | That COM port only. |

The PC and the ESP32 must be on the **same local network** (same router). The first time, Windows may ask to allow Mach3 through the firewall: allow it on private networks (the search uses a UDP broadcast).

Press **RESET** in Mach3. The status line shows `ESP32: connected on TCP:192.168.1.50 - 4 motors`.

## 3. Several machines on one network: pairing

Every **ESP32** has a board name from its factory MAC: **`ESP32-Motion-B2C3`** (also the name of its setup network). Every **Mach3** gets the same kind of ID the first time the plugin runs: computer name + the end of the PC's network MAC, e.g. **`OFICINA-7A31`** (`.ini` key `MachId`), plus a display name (`MachName`, the computer name) and its Mach3 profile (e.g. `Mach3Mill`).

A board is **paired** with one Mach3. The pairing is kept in the ESP32 flash after power off.

| Situation | What the plugin does over Wi-Fi |
|---|---|
| This Mach3 is paired with a board (`PairedEsp=B2C3`) | connects only to that board, wherever its IP is |
| Not paired, exactly one board is free and not paired with another Mach3 | connects to it by itself |
| Not paired, several free boards | connects to none; the status line lists them |
| The board is paired with another Mach3 | the board refuses; the status line says which Mach3 owns it |
| `Port=WIFI:B2C3` | only that board |

### The page: two tabs

Every board serves the same page. Open any of them (`http://router.local`, `http://esp32-motion.local`, ...): the view of the workshop is the same.

- **Wi-Fi** - network, signal and address, and the fields to change or forget the network. It is the first tab while the board has no network; once connected, the page opens on **Machines**.
- **Machines** - every ESP32 Motion board on the network: `ESP32-Motion-XXXX`, machine name, paired Mach3 and state (**Stopped**, **Running**, **E-stop**). The board you opened is marked **you are here**. Tap a board to open it:
  - **Pairing** - a menu with every Mach3 seen on the network (also those only searching for a board), then **Pair**; **Unpair** below it. The page sends the request straight to that board, and you confirm by pressing the **BOOT** button **of that board** within 30 s (proof that you are at the machine).
  - **Machine name** - e.g. `router`: the board's address becomes `http://router.local`.

### First setup: Wi-Fi, then pairing

1. Join `ESP32-Motion-XXXX` with the phone. The setup page opens by itself ("Sign in to network"); if it does not, open http://192.168.4.1. If the phone says the network has no internet, choose **Stay connected** (or turn mobile data off for a moment). Enter your Wi-Fi and press **Connect**.
2. The board joins your network while the phone stays connected to it, and shows **Connected to ... - now at http://esp32-motion.local**.
3. **Pair with a Mach3**: open Mach3 on the PC that will drive the machine; it appears in the menu in a few seconds. Choose it, press Pair, press BOOT. Or **Skip for now**.

### Rules

- **Pairing can change while the machine runs.** If the Mach3 that is driving the machine is no longer the paired one (unpaired, or the board paired with another Mach3), **the machine stops at once (E-stop)** and Mach3 shows `ESP32: pairing changed on the board - machine stopped (E-stop)`.
- **By USB**: connecting a Mach3 by the USB cable pairs the board with it (turn this off with `PairOnUsb=0`). USB always works, paired or not: the cable already shows which PC drives which machine.
- **Unpair**: on the page (+ BOOT), by pairing with another Mach3, or by holding BOOT for 3 s while powering on (this also forgets the Wi-Fi network and the machine name). On the PC side, delete `PairedEsp=` in the `.ini`.
- Wi-Fi changes are accepted only while the machine is stopped.

### Names on the network

Give each machine a name: its address becomes `http://<name>.local`. Boards left with the default name share `esp32-motion.local`: the first one keeps it, the next ones are renamed `esp32-motion-2.local` and so on by the network name service. The Machines tab of any board leads to all of them.

## 4. Safety over Wi-Fi

Wi-Fi is less predictable than a cable: a packet can be delayed 50-200 ms now and then. The link therefore uses larger margins, with the same safety rules as USB:

| | USB | Wi-Fi |
|---|---|---|
| ESP32 watchdog (no frame -> E-stop) | 150 ms | 400 ms |
| Plugin ack timeout (MOVE not confirmed -> E-stop) | 150 ms | 400 ms |
| Motion queued ahead during G-code (`BufferMs` / `WifiBufferMs`) | 80 ms | 250 ms |
| Motion queued ahead while jogging (`JogBufferMs` / `WifiJogBufferMs`) | 40 ms | 150 ms |

- Feed Hold, Stop and releasing a jog key act after the queued motion, so over Wi-Fi they react a little later (about 250 ms / 150 ms). The E-stop input and the limit switches are not affected: they act inside the ESP32 interrupt.
- **Only one link drives the machine.** The other link can take over only while the motors are disabled or in E-stop. A second PC that connects while the machine runs gets status answers only; its commands are ignored.
- If Wi-Fi drops while the machine runs, the watchdog stops it within 400 ms (E-stop, press RESET when the link is back).
- Keep the machine on a **trusted network**. Once paired, a board accepts only its own Mach3 over Wi-Fi; an unpaired board accepts any Mach3 while it is stopped. The open setup network exists only while the ESP32 has no working Wi-Fi; to protect it too, set `AP_PASS` in the sketch (8+ characters).

## 5. Tips

- Put the router (or an access point) near the machine and use 2.4 GHz with a good signal (better than -70 dBm on the status page).
- If Wi-Fi E-stops happen during jobs, raise `WifiBufferMs` (for example 400) or use the USB cable for long jobs.
- Building without Wi-Fi: set `#define WIFI_ENABLE 0` at the top of the sketch.

## 6. Technical notes

- TCP port **5150**: the same frames as USB (see [protocol.md](protocol.md)), one client at a time, `TCP_NODELAY` on both ends, Wi-Fi power save off.
- UDP port **5151**: the plugin broadcasts `ESP32MOTION?`; each ESP32 answers `ESP32MOTION <name> <version> <board id> <free|busy> <paired Mach3 ID or ->`. The boards also ask each other every 15 s to build the list on their pages.
- Fixed address: **http://esp32-motion.local** (mDNS, service `_esp32motion._tcp`), the same on every board. The setup network name ends with the last 4 hex digits of the chip's factory MAC (`ESP32-Motion-XXXX`): fixed for each board, different between boards, so two machines never share a setup network. With two ESP32 Motion boards on the same Wi-Fi, use their IP addresses (`Port=TCP:192.168.x.x`) instead of the name.
- The link that sent the last accepted `HELLO` is the active one; the watchdog length follows it.
- The pulse interrupt runs alone on CPU core 1; Wi-Fi and the communication run on core 0, so neither delays the other. Wi-Fi transmits at 15 dBm to keep current peaks low.
- If the ESP32 restarted because of a crash, a watchdog or a power dip, it starts the next time **without Wi-Fi** (USB only), so it cannot restart in a loop. Power it off and on to try Wi-Fi again. A weak USB port or a long thin cable can cause power dips when Wi-Fi starts: use a good cable or a 5 V supply, and a 470-1000 uF capacitor between 5 V and GND helps.
