// SerialLink.h - communication with the ESP32 over USB (COM port) or Wi-Fi (TCP), on its own thread.
// Port names: "COM5" = USB, "TCP:192.168.1.50" or "TCP:esp32-motion.local" = Wi-Fi.
#pragma once
#include <windows.h>
#include <stdint.h>
#include <deque>
#include "../common/esp_proto.h"

struct Slice { int16_t d[EP_MAX_AXES]; };

struct EspStatus {
    bool     valid = false;
    uint16_t freeSlices = 0;
    uint8_t  lastSeq = 0;
    uint8_t  flags = 0;
    uint16_t underruns = 0;
    uint8_t  axes = 0;                       // motors reported by the ESP32
    int32_t  pos[EP_MAX_AXES] = {0};
    DWORD    tick = 0;                       // GetTickCount() of the last status
};

// Board identity (EP_INFO, firmware >= 0.9.0)
struct EspInfo {
    bool valid = false;
    char chip[8] = "";            // board ID, e.g. "B2C3"
    char name[EP_ID_MAX + 1] = "";
    char paired[EP_ID_MAX + 1] = "";   // Mach3 ID it is paired with ("" = none)
};

// An ESP32 that answered the Wi-Fi search
struct FoundEsp {
    char port[32];                // "TCP:192.168.1.50"
    char name[EP_ID_MAX + 1];
    char chip[8];
    bool busy;
    char paired[EP_ID_MAX + 1];   // "" = not paired
};

// I/O state reported by firmware >= 0.6.0 (EP_IO_STATUS). valid stays false with older firmware.
struct IoStatus {
    bool     valid = false;
    uint8_t  inputs = 0;          // debounced, after the inversion sent in IOCFG (1 = active)
    uint8_t  raw = 0;             // raw samples (1 = optocoupler conducting)
    uint8_t  outputs = 0;
    uint8_t  flags = 0;           // EPIO_*
    uint8_t  homeState = 0;       // EP_HOME_*
    uint8_t  homeMotor = 0;
    int32_t  mpg = 0;             // MPG encoder count (4 per encoder cycle)
    int32_t  homePos = 0;         // latched position where the home switch opened
    int32_t  probePos[EP_MAX_AXES] = {0};
    uint32_t tickHz = 0;          // ESP32 pulse interrupt rate (0 = not reported)
    DWORD    tick = 0;
};

class SerialLink {
public:
    SerialLink();
    ~SerialLink();

    bool Open(const char *port, DWORD baud);
    static bool IsTcpName(const char *port) { return _strnicmp(port, "TCP:", 4) == 0; }
    bool IsTcp() const { return m_tcp; }

    // Automatic detection: opens the port, sends HELLO and waits for a valid
    // STATUS_REPLY (CRC ok) from the firmware. Static (safe to run on another thread).
    static bool Probe(const char *port, DWORD baud, DWORD timeoutMs);
    // Lists the existing COM ports (Windows registry), without duplicates.
    static int ListPorts(char ports[][32], int max);
    // Last 4 hex digits of this PC's first network adapter MAC (e.g. "7A31"); false if none.
    static bool MacSuffix(char out[8]);
    // Wi-Fi discovery: UDP broadcast, lists the ESP32s that answered.
    // The query carries this Mach3's ID, name and profile, so the boards can list it on their page.
    static int Discover(FoundEsp *out, int max, DWORD timeoutMs, const char *id, const char *name, const char *profile);
    // Identity of this Mach3, sent in HELLO (pairing). Set before Open.
    void SetClientId(const char *id, const char *name, const char *profile)
    {
        strncpy_s(m_clientId, id, _TRUNCATE);
        strncpy_s(m_clientName, name, _TRUNCATE);
        strncpy_s(m_clientProfile, profile, _TRUNCATE);
    }
    void SendPair(const char *id);       // pair the ESP32 with this ID (USB only; "" = unpair)
    EspInfo Info();
    void Close();
    bool IsOpen() const { return m_h != INVALID_HANDLE_VALUE || m_sock != (UINT_PTR)~0; }

    // Number of motors sent in each slice (1..6). Set before queueing.
    void SetAxes(int axes);
    int  Axes() const { return m_axes; }

    // Queue of slices (steps per time slice, per motor) to send to the ESP32.
    void QueueSlice(const Slice &s);
    size_t Queued();
    void ClearQueue();

    // Immediate commands (bypass the queue).
    void SendEstop();
    void SendEnable(bool on);
    void SendConfig(uint8_t stepInv, uint8_t dirInv, uint8_t enInv, uint16_t sliceUs);
    void SendSetPos(const int32_t *pos, int axes);
    void SendIoConfig(uint8_t invert, uint8_t estopMask, uint8_t limitMask, uint8_t debounceTicks, uint16_t pwmHz);
    void SendOutputs(uint8_t bits, uint16_t spindlePermille);
    void SendProbe(bool arm, uint8_t input);
    void SendHome(uint8_t motor, int8_t dir, uint8_t input, uint16_t fast, uint16_t slow, uint32_t accel, uint32_t maxTravel);
    void SendHomeAbort();

    IoStatus Io();

    EspStatus Status();
    int  DeviceBuffered();       // slices on the ESP32 (estimate, includes in-flight)
    bool Connected();            // a status arrived recently (300 ms USB, 800 ms Wi-Fi)
    bool AckLost();              // a MOVE unacknowledged for more than EP_ACK_TIMEOUT_MS (USB) / _WIFI_MS

private:
    static DWORD WINAPI ThreadProc(LPVOID p);
    void Run();
    void WriteFrame(uint8_t type, const uint8_t *payload, uint8_t len);
    void HandleRx(const uint8_t *buf, DWORD n);

    HANDLE m_h = INVALID_HANDLE_VALUE;
    UINT_PTR m_sock = (UINT_PTR)~0;   // SOCKET (INVALID_SOCKET when closed); winsock stays in the .cpp
    bool   m_tcp = false;
    bool   OpenTcp(const char *host);
    int    ReadSome(uint8_t *buf, int max);
    HANDLE m_thread = NULL;
    volatile bool m_stop = false;
    CRITICAL_SECTION m_cs;       // guards m_q, m_status, m_inFlight
    CRITICAL_SECTION m_wcs;      // serializes port writes
    std::deque<Slice> m_q;
    EspStatus m_status;
    IoStatus  m_io;
    EspInfo   m_info;
    char      m_clientId[EP_ID_MAX + 1] = "";
    char      m_clientName[EP_ID_MAX + 1] = "";
    char      m_clientProfile[EP_ID_MAX + 1] = "";
    void      SendHello();
    ep_parser m_parser;
    int      m_axes = 2;
    uint8_t  m_seq = 0;
    int      m_inFlight = 0;     // slices sent but not yet reflected in "free"
    bool     m_ackPending = false;
    DWORD    m_lastMoveTick = 0;
    void     ResetFlow();
};
