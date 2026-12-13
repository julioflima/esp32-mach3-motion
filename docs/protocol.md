# Serial protocol

[Back to the README](../README.md)

Defined in `common/esp_proto.h`, shared by the plugin, the firmware and the tests. USB serial, 921600 baud, 8N1, no flow control.

## Frame

| Byte | Content |
|---|---|
| 0 | `0xA5` (sync) |
| 1 | type |
| 2 | payload length (0-200) |
| 3 ... | payload |
| last | CRC-8 (poly 0x07, init 0) over type, length and payload |

All integers are little-endian. The parser keeps a window: on a bad CRC it drops only the sync byte and searches again, so a good frame hidden behind garbage is still found.

## PC -> ESP32

| Type | Name | Payload |
|---|---|---|
| `0x01` | MOVE | u8 seq, u8 n, u8 N, n x N x i16 steps (slice by slice, motor by motor) |
| `0x02` | STATUS | - (asks for a status) |
| `0x03` | ESTOP | - (stop, flush, latch) |
| `0x04` | ENABLE | u8 on (1 also clears the E-stop and the reasons) |
| `0x05` | CONFIG | u8 STEP invert mask, u8 DIR invert mask, u8 ENABLE invert, u16 slice length in us |
| `0x06` | SETPOS | u8 N, N x i32 position counters |
| `0x07` | HELLO | - (handshake, answered with a status) |
| `0x08` | IOCFG | u8 input invert mask, u8 E-stop mask, u8 limit mask, u8 filter (10 us units), u16 spindle PWM Hz |
| `0x09` | OUTPUTS | u8 OUT bits (OUT1 = bit 0), u16 spindle duty (0-1000) - no answer |
| `0x0A` | PROBE | u8 arm, u8 input index (0-3) |
| `0x0B` | HOME | u8 motor (0xFF = abort), i8 direction, u8 input index, u16 fast rate, u16 slow rate (steps/s), u32 acceleration (steps/s^2), u32 max travel (steps) |

CONFIG and IOCFG are applied only while the motors are disabled or in E-stop.

## ESP32 -> PC

Every answer and every 20 ms the ESP32 sends both frames below.

| Type | Name | Payload |
|---|---|---|
| `0x82` | STATUS_REPLY | u16 free slices, u8 last seq, u8 flags, u16 underruns, u8 N, N x i32 position |
| `0x83` | IO_STATUS | u8 inputs (filtered, after inversion), u8 raw inputs, u8 outputs, u8 I/O flags, u8 home state, u8 home motor, i32 MPG count, i32 home latch, u8 N, N x i32 probe latch, u16 tick rate / 100 |

STATUS_REPLY flags:

| Bit | Name | Meaning |
|---|---|---|
| 0x01 | ESTOP | in E-stop |
| 0x02 | ENABLED | enabled |
| 0x04 | MOVING | slices queued, running or homing |
| 0x08 | CRC_ERR | a bad frame since the last status |
| 0x10 | OVERFLOW | a MOVE was dropped (no space, E-stop or homing) |
| 0x20 | WATCHDOG | E-stop by the watchdog |
| 0x40 | SEQ_ERR | E-stop by a missing MOVE |
| 0x80 | INPUT | E-stop by the E-stop input or a limit (see I/O flags) |

IO_STATUS I/O flags: `0x01` probe armed, `0x02` probe hit, `0x04` limit trip, `0x08` E-stop input. Home state: 0 idle, 1 seek, 2 back off, 3 done, 4 fail.

## Flow control and integrity

```mermaid
%%{init: {'theme':'base','themeVariables':{'primaryColor':'#7c3aed','primaryTextColor':'#ffffff','primaryBorderColor':'#c4b5fd','lineColor':'#f59e0b','actorBkg':'#0f766e','actorTextColor':'#ffffff','actorBorder':'#5eead4','signalColor':'#f59e0b','signalTextColor':'#f59e0b','noteBkgColor':'#fde68a','noteTextColor':'#1f2937','noteBorderColor':'#b45309','labelBoxBkgColor':'#1d4ed8','labelTextColor':'#ffffff','loopTextColor':'#f59e0b'}}}%%
sequenceDiagram
  participant P as Plugin
  participant E as ESP32
  P->>E: HELLO
  E-->>P: STATUS (free=1023) + IO_STATUS
  P->>E: CONFIG, IOCFG, SETPOS, ENABLE
  loop every 1-2 ms while there is motion
    P->>E: MOVE seq=k (n slices, n <= free - in flight)
    E-->>P: STATUS (lastSeq=k, free)
  end
  Note over P,E: idle: STATUS every 20 ms keeps the watchdog fed
  Note over E: no frame for 150 ms then E-stop
  Note over E: MOVE seq != last+1 then E-stop
  Note over P: MOVE not acked in 150 ms then E-stop
```

- **Credit**: the plugin never sends more slices than the free space reported minus the slices still in flight, so the ESP32 buffer never overflows.
- **Sequence**: MOVE packets are numbered; after ENABLE the first one is accepted as is, then every packet must be `last + 1`.

## Wi-Fi transport

Over Wi-Fi the same frames travel over a TCP stream (port 5150, one client). The ESP32 keeps both links open; the link whose `HELLO` was accepted last is the active one, and a `HELLO` from the other link is accepted only while the motors are disabled or in E-stop. Frames from the inactive link do not feed the watchdog; `HELLO` and `STATUS` on it still get a `STATUS_REPLY` + `IO_STATUS`. On the active Wi-Fi link the watchdog is `EP_WATCHDOG_WIFI_MS` (400 ms) and the plugin ack timeout `EP_ACK_TIMEOUT_WIFI_MS` (400 ms). Discovery: UDP port 5151, query `ESP32MOTION?`, reply `ESP32MOTION <hostname> <version>`. Details: [wifi.md](wifi.md).

## Identity and pairing (>= 0.9.0)

- `HELLO` may carry the Mach3 ID: `u8 idLen` + chars (`[A-Za-z0-9-_]`, up to 24). The ESP32 answers `HELLO` with `STATUS_REPLY`, `IO_STATUS` and `INFO` (0x84: board ID, machine name, paired Mach3 ID, each as `u8 len` + chars).
- `PAIR` (0x0C, `u8 idLen` + chars, `idLen` 0 = unpair) is accepted **only over USB**, also while the machine runs; the ESP32 stores it in flash and answers with `INFO`. The board page can also pair (`POST /api/pair`, confirmed by the BOOT button). If the Mach3 driving the machine loses the pairing, the ESP32 enters E-stop with `EPIO_PAIR_CHANGED` (0x20) in `IO_STATUS`.
- `HELLO` may also carry the Mach3 name and profile after the ID (each `u8 len` + chars); the discovery query may carry `<Mach3 ID> <name> <profile>` so the boards list a Mach3 before it connects.
- HTTP API on port 80 (CORS open, used by the page of any board): `GET /api/state`, `POST /api/pair` (`id`, empty = unpair), `POST /api/name`, `POST /api/wifi` (`ssid`, `pass`), `POST /api/forget`, `POST /api/done`.
- Over Wi-Fi a paired ESP32 refuses a `HELLO` whose ID is not the paired one: it answers with `STATUS_REPLY` + `IO_STATUS` with `EPIO_DENIED` (0x10) + `INFO`, and that client never becomes the active link.

## Compatibility

- New frame types are ignored by older peers: a v0.5 plugin ignores `IO_STATUS`; a v0.5 firmware ignores `IOCFG`, `OUTPUTS`, `PROBE`, `HOME`.
- Existing frames never change their layout; fields are only appended (as the tick rate at the end of `IO_STATUS`), and readers accept longer payloads.
