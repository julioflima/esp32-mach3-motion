// SerialLink.cpp
#include "SerialLink.h"
#include <stdio.h>

SerialLink::SerialLink()
{
    InitializeCriticalSection(&m_cs);
    InitializeCriticalSection(&m_wcs);
    ep_parser_init(&m_parser);
}

SerialLink::~SerialLink()
{
    Close();
    DeleteCriticalSection(&m_cs);
    DeleteCriticalSection(&m_wcs);
}

bool SerialLink::Open(const char *port, DWORD baud)
{
    Close();
    char name[64];
    _snprintf_s(name, sizeof(name), _TRUNCATE, "\\\\.\\%s", port);   // suporta COM10+
    m_h = CreateFileA(name, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (m_h == INVALID_HANDLE_VALUE) return false;

    DCB dcb = {0};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(m_h, &dcb);
    dcb.BaudRate = baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;  // não resetar o ESP32 ao abrir a porta
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fOutX = dcb.fInX = FALSE;
    if (!SetCommState(m_h, &dcb)) { Close(); return false; }

    COMMTIMEOUTS to = {0};
    to.ReadIntervalTimeout = 2;
    to.ReadTotalTimeoutConstant = 5;   // leitura volta em <= ~5 ms
    to.WriteTotalTimeoutConstant = 100;
    SetCommTimeouts(m_h, &to);
    SetupComm(m_h, 8192, 8192);
    PurgeComm(m_h, PURGE_RXCLEAR | PURGE_TXCLEAR);

    ep_parser_init(&m_parser);
    m_stop = false;
    m_inFlight = 0;
    m_thread = CreateThread(NULL, 0, ThreadProc, this, 0, NULL);
    SetThreadPriority(m_thread, THREAD_PRIORITY_TIME_CRITICAL);

    WriteFrame(EP_HELLO, NULL, 0);
    return true;
}

void SerialLink::Close()
{
    if (m_thread) {
        m_stop = true;
        WaitForSingleObject(m_thread, 1000);
        CloseHandle(m_thread);
        m_thread = NULL;
    }
    if (m_h != INVALID_HANDLE_VALUE) { CloseHandle(m_h); m_h = INVALID_HANDLE_VALUE; }
    EnterCriticalSection(&m_cs);
    m_status = EspStatus();
    m_q.clear();
    LeaveCriticalSection(&m_cs);
}

void SerialLink::QueueSlice(int16_t dx, int16_t dy)
{
    EnterCriticalSection(&m_cs);
    m_q.push_back((uint16_t)dx | ((uint32_t)(uint16_t)dy << 16));
    LeaveCriticalSection(&m_cs);
}

size_t SerialLink::Queued()
{
    EnterCriticalSection(&m_cs);
    size_t n = m_q.size();
    LeaveCriticalSection(&m_cs);
    return n;
}

void SerialLink::ClearQueue()
{
    EnterCriticalSection(&m_cs);
    m_q.clear();
    LeaveCriticalSection(&m_cs);
}

void SerialLink::WriteFrame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (m_h == INVALID_HANDLE_VALUE) return;
    uint8_t f[EP_MAX_FRAME];
    int n = ep_build(f, type, payload, len);
    DWORD w = 0;
    EnterCriticalSection(&m_wcs);
    WriteFile(m_h, f, n, &w, NULL);
    LeaveCriticalSection(&m_wcs);
}

void SerialLink::SendEstop()
{
    ClearQueue();
    WriteFrame(EP_ESTOP, NULL, 0);
}

void SerialLink::SendEnable(bool on)
{
    ClearQueue();
    uint8_t b = on ? 1 : 0;
    WriteFrame(EP_ENABLE, &b, 1);
}

void SerialLink::SendConfig(uint8_t stepInv, uint8_t dirInv, uint8_t enInv, uint16_t sliceUs)
{
    uint8_t p[5] = { stepInv, dirInv, enInv, 0, 0 };
    ep_put16(p + 3, sliceUs);
    WriteFrame(EP_CONFIG, p, 5);
}

void SerialLink::SendSetPos(int32_t x, int32_t y)
{
    uint8_t p[8];
    ep_put32(p, (uint32_t)x);
    ep_put32(p + 4, (uint32_t)y);
    WriteFrame(EP_SETPOS, p, 8);
}

EspStatus SerialLink::Status()
{
    EnterCriticalSection(&m_cs);
    EspStatus s = m_status;
    LeaveCriticalSection(&m_cs);
    return s;
}

int SerialLink::DeviceBuffered()
{
    EnterCriticalSection(&m_cs);
    int n = m_status.valid ? (EP_DEVICE_RING - 1) - (int)m_status.freeSlices + m_inFlight : 0;
    LeaveCriticalSection(&m_cs);
    return n < 0 ? 0 : n;
}

bool SerialLink::Connected()
{
    EspStatus s = Status();
    return s.valid && (GetTickCount() - s.tick) < 500;
}

void SerialLink::HandleRx(const uint8_t *buf, DWORD n)
{
    for (DWORD i = 0; i < n; i++) {
        ep_push(&m_parser, buf[i]);
        int r;
        while ((r = ep_poll(&m_parser)) != 0) {
        if (r != 1 || m_parser.type != EP_STATUS_REPLY || m_parser.len < EP_STATUS_LEN) continue;
        const uint8_t *b = m_parser.buf;
        EnterCriticalSection(&m_cs);
        m_status.valid = true;
        m_status.freeSlices = ep_get16(b);
        m_status.lastSeq = b[2];
        m_status.flags = b[3];
        m_status.pos[0] = (int32_t)ep_get32(b + 4);
        m_status.pos[1] = (int32_t)ep_get32(b + 8);
        m_status.underruns = ep_get16(b + 12);
        m_status.tick = GetTickCount();
        // o ESP32 responde a cada MOVE; quando o seq confirmado alcança o último
        // enviado, o "free" informado já inclui tudo que mandamos.
        if (m_status.lastSeq == m_seq) m_inFlight = 0;
        LeaveCriticalSection(&m_cs);
        }
    }
}

DWORD WINAPI SerialLink::ThreadProc(LPVOID p)
{
    ((SerialLink *)p)->Run();
    return 0;
}

void SerialLink::Run()
{
    uint8_t rx[512];
    DWORD lastPoll = 0;

    while (!m_stop) {
        DWORD n = 0;
        if (ReadFile(m_h, rx, sizeof(rx), &n, NULL) && n) HandleRx(rx, n);

        // Quanto podemos mandar? free informado - o que ainda está "em voo".
        EnterCriticalSection(&m_cs);
        int credit = m_status.valid ? (int)m_status.freeSlices - m_inFlight : 0;
        int count = (int)m_q.size();
        if (count > credit) count = credit;
        if (count > EP_MAX_SLICES) count = EP_MAX_SLICES;
        uint8_t payload[2 + 4 * EP_MAX_SLICES];
        if (count > 0) {
            payload[0] = (uint8_t)(m_seq + 1);
            payload[1] = (uint8_t)count;
            for (int i = 0; i < count; i++) {
                uint32_t v = m_q.front();
                m_q.pop_front();
                ep_put16(payload + 2 + 4 * i, (uint16_t)(v & 0xFFFF));
                ep_put16(payload + 4 + 4 * i, (uint16_t)(v >> 16));
            }
            m_seq++;
            m_inFlight += count;
        }
        LeaveCriticalSection(&m_cs);

        if (count > 0) {
            WriteFrame(EP_MOVE, payload, (uint8_t)(2 + 4 * count));
            lastPoll = GetTickCount();
        } else if (GetTickCount() - lastPoll > 20) {
            WriteFrame(EP_STATUS, NULL, 0);  // mantém o link vivo e atualiza posição
            lastPoll = GetTickCount();
        }
    }
}
