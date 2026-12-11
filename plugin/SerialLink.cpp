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

static HANDLE OpenComRaw(const char *port, DWORD baud, DWORD readTimeoutMs)
{
    char name[64];
    _snprintf_s(name, sizeof(name), _TRUNCATE, "\\\\.\\%s", port);   // supports COM10+
    HANDLE h = CreateFileA(name, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) return h;
    DCB dcb = {0};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(h, &dcb);
    dcb.BaudRate = baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;  // do not reset the ESP32 when opening the port
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fOutX = dcb.fInX = FALSE;
    if (!SetCommState(h, &dcb)) { CloseHandle(h); return INVALID_HANDLE_VALUE; }
    COMMTIMEOUTS to = {0};
    to.ReadIntervalTimeout = 2;
    to.ReadTotalTimeoutConstant = readTimeoutMs;   // the serial thread wakes at least this often
    to.WriteTotalTimeoutConstant = 100;
    SetCommTimeouts(h, &to);
    SetupComm(h, 8192, 8192);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return h;
}

bool SerialLink::Probe(const char *port, DWORD baud, DWORD timeoutMs)
{
    HANDLE h = OpenComRaw(port, baud, 20);
    if (h == INVALID_HANDLE_VALUE) return false;   // missing or in use
    ep_parser p;
    ep_parser_init(&p);
    uint8_t hello[4];
    int hn = ep_build(hello, EP_HELLO, NULL, 0);
    DWORD start = GetTickCount(), lastHello = 0;
    bool found = false;
    while (!found && GetTickCount() - start < timeoutMs) {
        // resend every 200 ms: opening the port may reset the ESP32 (boot ~0.5 s)
        if (lastHello == 0 || GetTickCount() - lastHello >= 200) {
            DWORD w = 0;
            WriteFile(h, hello, hn, &w, NULL);
            lastHello = GetTickCount();
        }
        uint8_t rx[256];
        DWORD n = 0;
        if (ReadFile(h, rx, sizeof(rx), &n, NULL) && n) {
            for (DWORD i = 0; i < n && !found; i++) {
                ep_push(&p, rx[i]);
                int r;
                while ((r = ep_poll(&p)) != 0)
                    if (r == 1 && p.type == EP_STATUS_REPLY && p.len >= EP_STATUS_HDR &&
                        p.buf[6] >= 1 && p.buf[6] <= EP_MAX_AXES && p.len == EP_STATUS_LEN(p.buf[6]))
                        found = true;
            }
        }
    }
    CloseHandle(h);
    return found;
}

int SerialLink::ListPorts(char ports[][32], int max)
{
    int count = 0;
    HKEY key;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) != ERROR_SUCCESS)
        return 0;
    for (DWORD i = 0; count < max; i++) {
        char name[256], data[32];
        DWORD nlen = sizeof(name), dlen = sizeof(data), type = 0;
        LONG r = RegEnumValueA(key, i, name, &nlen, NULL, &type, (LPBYTE)data, &dlen);
        if (r == ERROR_NO_MORE_ITEMS) break;
        if (r != ERROR_SUCCESS || type != REG_SZ) continue;
        data[sizeof(data) - 1] = 0;
        bool dup = false;
        for (int k = 0; k < count; k++) if (_stricmp(ports[k], data) == 0) dup = true;
        if (!dup) strcpy_s(ports[count++], 32, data);
    }
    RegCloseKey(key);
    return count;
}

bool SerialLink::Open(const char *port, DWORD baud)
{
    Close();
    m_h = OpenComRaw(port, baud, 1);   // reads return within ~1 ms: low latency for acks and credit
    if (m_h == INVALID_HANDLE_VALUE) return false;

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
    m_io = IoStatus();
    m_q.clear();
    LeaveCriticalSection(&m_cs);
}

void SerialLink::SetAxes(int axes)
{
    if (axes < 1) axes = 1;
    if (axes > EP_MAX_AXES) axes = EP_MAX_AXES;
    EnterCriticalSection(&m_cs);
    m_axes = axes;
    LeaveCriticalSection(&m_cs);
}

void SerialLink::QueueSlice(const Slice &s)
{
    EnterCriticalSection(&m_cs);
    m_q.push_back(s);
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

void SerialLink::ResetFlow()
{
    EnterCriticalSection(&m_cs);
    m_q.clear();
    m_inFlight = 0;
    m_ackPending = false;
    LeaveCriticalSection(&m_cs);
}

bool SerialLink::AckLost()
{
    EnterCriticalSection(&m_cs);
    bool lost = m_ackPending && (GetTickCount() - m_lastMoveTick) > EP_ACK_TIMEOUT_MS;
    LeaveCriticalSection(&m_cs);
    return lost;
}

void SerialLink::SendEstop()
{
    ResetFlow();
    WriteFrame(EP_ESTOP, NULL, 0);
}

void SerialLink::SendEnable(bool on)
{
    ResetFlow();
    uint8_t b = on ? 1 : 0;
    WriteFrame(EP_ENABLE, &b, 1);
}

void SerialLink::SendConfig(uint8_t stepInv, uint8_t dirInv, uint8_t enInv, uint16_t sliceUs)
{
    uint8_t p[5] = { stepInv, dirInv, enInv, 0, 0 };
    ep_put16(p + 3, sliceUs);
    WriteFrame(EP_CONFIG, p, 5);
}

void SerialLink::SendSetPos(const int32_t *pos, int axes)
{
    if (axes > EP_MAX_AXES) axes = EP_MAX_AXES;
    uint8_t p[1 + 4 * EP_MAX_AXES];
    p[0] = (uint8_t)axes;
    for (int a = 0; a < axes; a++) ep_put32(p + 1 + 4 * a, (uint32_t)pos[a]);
    WriteFrame(EP_SETPOS, p, (uint8_t)(1 + 4 * axes));
}

void SerialLink::SendIoConfig(uint8_t invert, uint8_t estopMask, uint8_t limitMask, uint8_t debounceTicks, uint16_t pwmHz)
{
    uint8_t p[6] = { invert, estopMask, limitMask, debounceTicks, 0, 0 };
    ep_put16(p + 4, pwmHz);
    WriteFrame(EP_IOCFG, p, 6);
}

void SerialLink::SendOutputs(uint8_t bits, uint16_t spindlePermille)
{
    uint8_t p[3] = { bits, 0, 0 };
    ep_put16(p + 1, spindlePermille);
    WriteFrame(EP_OUTPUTS, p, 3);
}

void SerialLink::SendProbe(bool arm, uint8_t input)
{
    uint8_t p[2] = { (uint8_t)(arm ? 1 : 0), input };
    WriteFrame(EP_PROBE, p, 2);
}

void SerialLink::SendHome(uint8_t motor, int8_t dir, uint8_t input, uint16_t fast, uint16_t slow, uint32_t accel, uint32_t maxTravel)
{
    uint8_t p[15] = { motor, (uint8_t)dir, input };
    ep_put16(p + 3, fast);
    ep_put16(p + 5, slow);
    ep_put32(p + 7, accel);
    ep_put32(p + 11, maxTravel);
    WriteFrame(EP_HOME, p, 15);
}

void SerialLink::SendHomeAbort()
{
    uint8_t p = 0xFF;
    WriteFrame(EP_HOME, &p, 1);
}

IoStatus SerialLink::Io()
{
    EnterCriticalSection(&m_cs);
    IoStatus s = m_io;
    LeaveCriticalSection(&m_cs);
    return s;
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
    return s.valid && (GetTickCount() - s.tick) < 300;
}

void SerialLink::HandleRx(const uint8_t *buf, DWORD n)
{
    for (DWORD i = 0; i < n; i++) {
        ep_push(&m_parser, buf[i]);
        int r;
        while ((r = ep_poll(&m_parser)) != 0) {
            if (r == 1 && m_parser.type == EP_IO_STATUS && m_parser.len >= EP_IO_STATUS_HDR + 1) {
                const uint8_t *b = m_parser.buf;
                int ax = b[EP_IO_STATUS_HDR];
                if (ax > EP_MAX_AXES || m_parser.len < EP_IO_STATUS_LEN(ax)) continue;
                EnterCriticalSection(&m_cs);
                m_io.valid = true;
                m_io.inputs = b[0];
                m_io.raw = b[1];
                m_io.outputs = b[2];
                m_io.flags = b[3];
                m_io.homeState = b[4];
                m_io.homeMotor = b[5];
                m_io.mpg = (int32_t)ep_get32(b + 6);
                m_io.homePos = (int32_t)ep_get32(b + 10);
                for (int a = 0; a < EP_MAX_AXES; a++)
                    m_io.probePos[a] = (a < ax) ? (int32_t)ep_get32(b + EP_IO_STATUS_HDR + 1 + 4 * a) : 0;
                if (m_parser.len >= EP_IO_STATUS_LEN(ax) + 2) m_io.tickHz = ep_get16(b + EP_IO_STATUS_LEN(ax)) * 100u;
                m_io.tick = GetTickCount();
                LeaveCriticalSection(&m_cs);
                continue;
            }
            if (r != 1 || m_parser.type != EP_STATUS_REPLY || m_parser.len < EP_STATUS_HDR) continue;
            const uint8_t *b = m_parser.buf;
            int ax = b[6];
            if (ax > EP_MAX_AXES || m_parser.len < EP_STATUS_LEN(ax)) continue;
            EnterCriticalSection(&m_cs);
            m_status.valid = true;
            m_status.freeSlices = ep_get16(b);
            m_status.lastSeq = b[2];
            m_status.flags = b[3];
            m_status.underruns = ep_get16(b + 4);
            m_status.axes = (uint8_t)ax;
            for (int a = 0; a < EP_MAX_AXES; a++)
                m_status.pos[a] = (a < ax) ? (int32_t)ep_get32(b + EP_STATUS_HDR + 4 * a) : 0;
            m_status.tick = GetTickCount();
            // The ESP32 answers every MOVE; once the acknowledged seq reaches the last
            // one sent, the reported "free" already accounts for everything we sent.
            if (m_status.lastSeq == m_seq) { m_inFlight = 0; m_ackPending = false; }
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

        // How much can we send? reported free - what is still "in flight".
        uint8_t payload[EP_MAX_PAYLOAD];
        int len = 0;
        EnterCriticalSection(&m_cs);
        int ax = m_axes;
        int credit = m_status.valid ? (int)m_status.freeSlices - m_inFlight : 0;
        int count = (int)m_q.size();
        if (count > credit) count = credit;
        if (count > EP_SLICES_PER_PACKET(ax)) count = EP_SLICES_PER_PACKET(ax);
        if (count > 0) {
            payload[0] = (uint8_t)(m_seq + 1);
            payload[1] = (uint8_t)count;
            payload[2] = (uint8_t)ax;
            len = 3;
            for (int i = 0; i < count; i++) {
                const Slice &s = m_q.front();
                for (int a = 0; a < ax; a++, len += 2) ep_put16(payload + len, (uint16_t)s.d[a]);
                m_q.pop_front();
            }
            m_seq++;
            m_inFlight += count;
            if (!m_ackPending) m_lastMoveTick = GetTickCount();   // measured from the oldest unacknowledged one
            m_ackPending = true;
        }
        LeaveCriticalSection(&m_cs);

        if (len > 0) {
            WriteFrame(EP_MOVE, payload, (uint8_t)len);
            lastPoll = GetTickCount();
        } else if (GetTickCount() - lastPoll > 20) {
            WriteFrame(EP_STATUS, NULL, 0);  // keeps the link alive and refreshes the position
            lastPoll = GetTickCount();
        }
    }
}
