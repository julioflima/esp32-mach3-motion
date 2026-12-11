// SerialLink.h — comunicação com o ESP32 via porta COM (Win32), em thread própria.
#pragma once
#include <windows.h>
#include <stdint.h>
#include <deque>
#include "../common/esp_proto.h"

struct EspStatus {
    bool     valid = false;
    uint16_t freeSlices = 0;
    uint8_t  lastSeq = 0;
    uint8_t  flags = 0;
    int32_t  pos[EP_AXES] = {0, 0};
    uint16_t underruns = 0;
    DWORD    tick = 0;           // GetTickCount() do último status recebido
};

class SerialLink {
public:
    SerialLink();
    ~SerialLink();

    bool Open(const char *port, DWORD baud);
    void Close();
    bool IsOpen() const { return m_h != INVALID_HANDLE_VALUE; }

    // Fila de fatias (passos por fatia de tempo) a enviar ao ESP32.
    void QueueSlice(int16_t dx, int16_t dy);
    size_t Queued();
    void ClearQueue();

    // Comandos imediatos (furam a fila).
    void SendEstop();
    void SendEnable(bool on);
    void SendConfig(uint8_t stepInv, uint8_t dirInv, uint8_t enInv, uint16_t sliceUs);
    void SendSetPos(int32_t x, int32_t y);

    EspStatus Status();
    int DeviceBuffered();        // fatias no ESP32 (estimado, inclui as em voo)
    bool Connected();            // recebeu status nos últimos 500 ms

private:
    static DWORD WINAPI ThreadProc(LPVOID p);
    void Run();
    void WriteFrame(uint8_t type, const uint8_t *payload, uint8_t len);
    void HandleRx(const uint8_t *buf, DWORD n);

    HANDLE m_h = INVALID_HANDLE_VALUE;
    HANDLE m_thread = NULL;
    volatile bool m_stop = false;
    CRITICAL_SECTION m_cs;       // protege m_q e m_status
    CRITICAL_SECTION m_wcs;      // serializa escritas na porta
    std::deque<uint32_t> m_q;    // (dx & 0xFFFF) | (dy << 16)
    EspStatus m_status;
    ep_parser m_parser;
    uint8_t  m_seq = 0;
    int      m_inFlight = 0;     // fatias enviadas ainda não refletidas no "free"
    uint8_t  m_ackSeq = 0;
};
