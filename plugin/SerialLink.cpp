// SerialLink.cpp
#include <winsock2.h>          // before windows.h (included by SerialLink.h)
#include <ws2tcpip.h>
#include <iphlpapi.h>
#include "SerialLink.h"
#include <stdio.h>
#include <stdlib.h>

bool SerialLink::MacSuffix(char out[8])
{
    ULONG len = 0;
    if (GetAdaptersInfo(NULL, &len) != ERROR_BUFFER_OVERFLOW || len == 0) return false;
    IP_ADAPTER_INFO *info = (IP_ADAPTER_INFO *)malloc(len);
    if (!info) return false;
    bool ok = false;
    if (GetAdaptersInfo(info, &len) == NO_ERROR) {
        for (IP_ADAPTER_INFO *a = info; a && !ok; a = a->Next) {
            if (a->AddressLength < 6) continue;
            if (a->Type == MIB_IF_TYPE_LOOPBACK) continue;
            _snprintf_s(out, 8, _TRUNCATE, "%02X%02X", a->Address[a->AddressLength - 2], a->Address[a->AddressLength - 1]);
            ok = true;
        }
    }
    free(info);
    return ok;
}

static bool NetInit()
{
    static bool ok = false;
    if (!ok) { WSADATA w; ok = WSAStartup(MAKEWORD(2, 2), &w) == 0; }
    return ok;
}

// TCP connection with a timeout; returns INVALID_SOCKET on failure.
// host: "192.168.1.50", "name.local" or either with ":port".
static SOCKET ConnectTcp(const char *host, DWORD timeoutMs)
{
    if (!NetInit()) return INVALID_SOCKET;
    char h[64];
    strncpy_s(h, host, _TRUNCATE);
    char port[8];
    _snprintf_s(port, sizeof(port), _TRUNCATE, "%d", EP_TCP_PORT);
    char *colon = strchr(h, ':');
    if (colon) { *colon = 0; strncpy_s(port, colon + 1, _TRUNCATE); }

    addrinfo hints = {0}, *res = NULL;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(h, port, &hints, &res) != 0 || !res) return INVALID_SOCKET;
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) { freeaddrinfo(res); return s; }
    u_long nb = 1;
    ioctlsocket(s, FIONBIO, &nb);
    connect(s, res->ai_addr, (int)res->ai_addrlen);
    freeaddrinfo(res);
    fd_set w, e;
    FD_ZERO(&w); FD_SET(s, &w);
    FD_ZERO(&e); FD_SET(s, &e);
    timeval tv = { (long)(timeoutMs / 1000), (long)((timeoutMs % 1000) * 1000) };
    if (select(0, NULL, &w, &e, &tv) <= 0 || FD_ISSET(s, &e)) { closesocket(s); return INVALID_SOCKET; }
    nb = 0;
    ioctlsocket(s, FIONBIO, &nb);
    BOOL one = TRUE;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));   // no batching delay
    return s;
}

// Waits up to waitMs for data, then reads what is there. <0 = connection lost.
static int TcpRead(SOCKET s, uint8_t *buf, int max, DWORD waitMs)
{
    fd_set r;
    FD_ZERO(&r); FD_SET(s, &r);
    timeval tv = { 0, (long)(waitMs * 1000) };
    int k = select(0, &r, NULL, NULL, &tv);
    if (k < 0) return -1;
    if (k == 0) return 0;
    int n = recv(s, (char *)buf, max, 0);
    return n > 0 ? n : -1;
}

static bool IsStatusFrame(ep_parser *p)
{
    return p->type == EP_STATUS_REPLY && p->len >= EP_STATUS_HDR &&
           p->buf[6] >= 1 && p->buf[6] <= EP_MAX_AXES && p->len == EP_STATUS_LEN(p->buf[6]);
}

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
    if (IsTcpName(port)) {
        SOCKET s = ConnectTcp(port + 4, timeoutMs);
        if (s == INVALID_SOCKET) return false;
        uint8_t hello[4];
        int hn = ep_build(hello, EP_HELLO, NULL, 0);
        send(s, (const char *)hello, hn, 0);
        ep_parser p;
        ep_parser_init(&p);
        bool found = false;
        DWORD start = GetTickCount();
        while (!found && GetTickCount() - start < timeoutMs) {
            uint8_t rx[256];
            int n = TcpRead(s, rx, sizeof(rx), 20);
            if (n < 0) break;
            for (int i = 0; i < n && !found; i++) {
                ep_push(&p, rx[i]);
                int r;
                while ((r = ep_poll(&p)) != 0) if (r == 1 && IsStatusFrame(&p)) found = true;
            }
        }
        closesocket(s);
        return found;
    }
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
                    if (r == 1 && IsStatusFrame(&p)) found = true;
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

int SerialLink::Discover(FoundEsp *out, int max, DWORD timeoutMs, const char *id, const char *name, const char *profile)
{
    if (!NetInit()) return 0;
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) return 0;
    BOOL one = TRUE;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, (const char *)&one, sizeof(one));
    sockaddr_in to = {0};
    to.sin_family = AF_INET;
    to.sin_port = htons(EP_UDP_PORT);
    to.sin_addr.s_addr = INADDR_BROADCAST;
    char q[128];
    _snprintf_s(q, sizeof(q), _TRUNCATE, "%s %s %s %s", EP_DISCOVER_QUERY, id && id[0] ? id : "-",
                name && name[0] ? name : "-", profile && profile[0] ? profile : "-");
    int count = 0;
    DWORD start = GetTickCount(), lastSend = 0;
    while (GetTickCount() - start < timeoutMs && count < max) {
        if (lastSend == 0 || GetTickCount() - lastSend > 300) {     // UDP can be lost: repeat
            sendto(s, q, (int)strlen(q), 0, (sockaddr *)&to, sizeof(to));
            lastSend = GetTickCount();
        }
        fd_set r;
        FD_ZERO(&r); FD_SET(s, &r);
        timeval tv = { 0, 50000 };
        if (select(0, &r, NULL, NULL, &tv) <= 0) continue;
        char a[96];
        sockaddr_in from = {0};
        int flen = sizeof(from);
        int n = recvfrom(s, a, sizeof(a) - 1, 0, (sockaddr *)&from, &flen);
        if (n <= 0) continue;
        a[n] = 0;
        if (strncmp(a, EP_DISCOVER_REPLY " ", strlen(EP_DISCOVER_REPLY) + 1) != 0) continue;
        char ip[32];
        inet_ntop(AF_INET, &from.sin_addr, ip, sizeof(ip));
        FoundEsp f = {};
        _snprintf_s(f.port, sizeof(f.port), _TRUNCATE, "TCP:%s", ip);
        // "ESP32MOTION <name> <version> <chip> <free|busy> <paired or ->" (older firmware: name and version only)
        char name[32] = "", ver[16] = "", chip[8] = "", state[8] = "", paired[32] = "";
        sscanf_s(a + strlen(EP_DISCOVER_REPLY) + 1, "%31s %15s %7s %7s %31s", name, (unsigned)sizeof(name),
                 ver, (unsigned)sizeof(ver), chip, (unsigned)sizeof(chip), state, (unsigned)sizeof(state), paired, (unsigned)sizeof(paired));
        strncpy_s(f.name, name, _TRUNCATE);
        strncpy_s(f.chip, chip, _TRUNCATE);
        f.busy = _stricmp(state, "busy") == 0;
        if (strcmp(paired, "-") != 0) strncpy_s(f.paired, paired, _TRUNCATE);
        bool dup = false;
        for (int k = 0; k < count; k++) if (_stricmp(out[k].port, f.port) == 0) dup = true;
        if (!dup) out[count++] = f;
    }
    closesocket(s);
    return count;
}

bool SerialLink::OpenTcp(const char *host)
{
    SOCKET s = ConnectTcp(host, 1500);
    if (s == INVALID_SOCKET) return false;
    m_sock = (UINT_PTR)s;
    m_tcp = true;
    return true;
}

int SerialLink::ReadSome(uint8_t *buf, int max)
{
    if (m_tcp) {
        int n = TcpRead((SOCKET)m_sock, buf, max, 1);
        if (n < 0) { Sleep(5); return 0; }      // connection lost: Connected() turns false
        return n;
    }
    DWORD n = 0;
    if (ReadFile(m_h, buf, max, &n, NULL)) return (int)n;
    return 0;
}

bool SerialLink::Open(const char *port, DWORD baud)
{
    Close();
    if (IsTcpName(port)) {
        if (!OpenTcp(port + 4)) return false;
    } else {
        m_h = OpenComRaw(port, baud, 1);   // reads return within ~1 ms: low latency for acks and credit
        if (m_h == INVALID_HANDLE_VALUE) return false;
        m_tcp = false;
    }

    ep_parser_init(&m_parser);
    m_stop = false;
    m_inFlight = 0;
    m_thread = CreateThread(NULL, 0, ThreadProc, this, 0, NULL);
    SetThreadPriority(m_thread, THREAD_PRIORITY_TIME_CRITICAL);

    SendHello();
    return true;
}

void SerialLink::SendHello()
{
    uint8_t p[3 * (1 + EP_ID_MAX)];
    int k = 0;
    const char *f[3] = { m_clientId, m_clientName, m_clientProfile };
    for (int i = 0; i < 3; i++) {
        uint8_t n = (uint8_t)strnlen(f[i], EP_ID_MAX);
        p[k++] = n;
        memcpy(p + k, f[i], n);
        k += n;
    }
    WriteFrame(EP_HELLO, p, (uint8_t)k);
}

void SerialLink::SendPair(const char *id)
{
    uint8_t p[1 + EP_ID_MAX];
    uint8_t n = (uint8_t)strnlen(id, EP_ID_MAX);
    p[0] = n;
    memcpy(p + 1, id, n);
    WriteFrame(EP_PAIR, p, (uint8_t)(1 + n));
}

EspInfo SerialLink::Info()
{
    EnterCriticalSection(&m_cs);
    EspInfo i = m_info;
    LeaveCriticalSection(&m_cs);
    return i;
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
    if (m_sock != (UINT_PTR)INVALID_SOCKET) { closesocket((SOCKET)m_sock); m_sock = (UINT_PTR)INVALID_SOCKET; }
    m_tcp = false;
    EnterCriticalSection(&m_cs);
    m_status = EspStatus();
    m_io = IoStatus();
    m_info = EspInfo();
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
    if (!IsOpen()) return;
    uint8_t f[EP_MAX_FRAME];
    int n = ep_build(f, type, payload, len);
    DWORD w = 0;
    EnterCriticalSection(&m_wcs);
    if (m_tcp) send((SOCKET)m_sock, (const char *)f, n, 0);
    else WriteFile(m_h, f, n, &w, NULL);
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
    DWORD limit = m_tcp ? EP_ACK_TIMEOUT_WIFI_MS : EP_ACK_TIMEOUT_MS;
    bool lost = m_ackPending && (GetTickCount() - m_lastMoveTick) > limit;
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
    return s.valid && (GetTickCount() - s.tick) < (m_tcp ? 800u : 300u);
}

void SerialLink::HandleRx(const uint8_t *buf, DWORD n)
{
    for (DWORD i = 0; i < n; i++) {
        ep_push(&m_parser, buf[i]);
        int r;
        while ((r = ep_poll(&m_parser)) != 0) {
            if (r == 1 && m_parser.type == EP_INFO) {
                const uint8_t *b = m_parser.buf;
                int len = m_parser.len, k = 0;
                EspInfo inf;
                char *dst[3] = { inf.chip, inf.name, inf.paired };
                size_t cap[3] = { sizeof(inf.chip), sizeof(inf.name), sizeof(inf.paired) };
                bool ok = true;
                for (int f = 0; f < 3 && ok; f++) {
                    if (k >= len) { ok = false; break; }
                    int n = b[k++];
                    if (k + n > len) { ok = false; break; }
                    int c = n < (int)cap[f] - 1 ? n : (int)cap[f] - 1;
                    memcpy(dst[f], b + k, c);
                    dst[f][c] = 0;
                    k += n;
                }
                if (ok) {
                    inf.valid = true;
                    EnterCriticalSection(&m_cs);
                    m_info = inf;
                    LeaveCriticalSection(&m_cs);
                }
                continue;
            }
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
        int n = ReadSome(rx, sizeof(rx));
        if (n > 0) HandleRx(rx, (DWORD)n);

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
