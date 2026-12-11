// SerialLink.h - communication with the ESP32 through a COM port (Win32), on its own thread.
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

    // Automatic detection: opens the port, sends HELLO and waits for a valid
    // STATUS_REPLY (CRC ok) from the firmware. Static (safe to run on another thread).
    static bool Probe(const char *port, DWORD baud, DWORD timeoutMs);
    // Lists the existing COM ports (Windows registry), without duplicates.
    static int ListPorts(char ports[][32], int max);
    void Close();
    bool IsOpen() const { return m_h != INVALID_HANDLE_VALUE; }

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
    bool Connected();            // a status arrived within the last 300 ms
    bool AckLost();              // a MOVE has been unacknowledged for more than EP_ACK_TIMEOUT_MS

private:
    static DWORD WINAPI ThreadProc(LPVOID p);
    void Run();
    void WriteFrame(uint8_t type, const uint8_t *payload, uint8_t len);
    void HandleRx(const uint8_t *buf, DWORD n);

    HANDLE m_h = INVALID_HANDLE_VALUE;
    HANDLE m_thread = NULL;
    volatile bool m_stop = false;
    CRITICAL_SECTION m_cs;       // guards m_q, m_status, m_inFlight
    CRITICAL_SECTION m_wcs;      // serializes port writes
    std::deque<Slice> m_q;
    EspStatus m_status;
    IoStatus  m_io;
    ep_parser m_parser;
    int      m_axes = 2;
    uint8_t  m_seq = 0;
    int      m_inFlight = 0;     // slices sent but not yet reflected in "free"
    bool     m_ackPending = false;
    DWORD    m_lastMoveTick = 0;
    void     ResetFlow();
};
