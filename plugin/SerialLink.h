// SerialLink.h — comunicação com o ESP32 via porta COM (Win32), em thread própria.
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
    uint8_t  axes = 0;                       // motores que o ESP32 informa ter
    int32_t  pos[EP_MAX_AXES] = {0};
    DWORD    tick = 0;                       // GetTickCount() do último status
};

class SerialLink {
public:
    SerialLink();
    ~SerialLink();

    bool Open(const char *port, DWORD baud);

    // Detecção automática: abre a porta, manda HELLO e espera um STATUS_REPLY
    // válido (CRC ok) do firmware. Não usa a instância (pode rodar em outra thread).
    static bool Probe(const char *port, DWORD baud, DWORD timeoutMs);
    // Lista as portas COM existentes (registro do Windows), sem duplicatas.
    static int ListPorts(char ports[][32], int max);
    void Close();
    bool IsOpen() const { return m_h != INVALID_HANDLE_VALUE; }

    // Quantos motores mandar em cada fatia (1..6). Defina antes de enfileirar.
    void SetAxes(int axes);
    int  Axes() const { return m_axes; }

    // Fila de fatias (passos por fatia de tempo, por motor) a enviar ao ESP32.
    void QueueSlice(const Slice &s);
    size_t Queued();
    void ClearQueue();

    // Comandos imediatos (furam a fila).
    void SendEstop();
    void SendEnable(bool on);
    void SendConfig(uint8_t stepInv, uint8_t dirInv, uint8_t enInv, uint16_t sliceUs);
    void SendSetPos(const int32_t *pos, int axes);

    EspStatus Status();
    int  DeviceBuffered();       // fatias no ESP32 (estimado, inclui as em voo)
    bool Connected();            // recebeu status nos últimos 300 ms
    bool AckLost();              // MOVE enviado sem confirmação há mais de EP_ACK_TIMEOUT_MS

private:
    static DWORD WINAPI ThreadProc(LPVOID p);
    void Run();
    void WriteFrame(uint8_t type, const uint8_t *payload, uint8_t len);
    void HandleRx(const uint8_t *buf, DWORD n);

    HANDLE m_h = INVALID_HANDLE_VALUE;
    HANDLE m_thread = NULL;
    volatile bool m_stop = false;
    CRITICAL_SECTION m_cs;       // protege m_q, m_status, m_inFlight
    CRITICAL_SECTION m_wcs;      // serializa escritas na porta
    std::deque<Slice> m_q;
    EspStatus m_status;
    ep_parser m_parser;
    int      m_axes = 2;
    uint8_t  m_seq = 0;
    int      m_inFlight = 0;     // fatias enviadas ainda não refletidas no "free"
    bool     m_ackPending = false;
    DWORD    m_lastMoveTick = 0;
    void     ResetFlow();
};
