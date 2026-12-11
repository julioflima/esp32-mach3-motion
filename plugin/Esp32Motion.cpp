// Esp32Motion.cpp — Plugin de movimento externo para Mach3: N motores (1 a 6) via ESP32 (USB serial).
//
// Como funciona:
//   * O Mach3 roda em modo EX_VMS: a cada fatia de tempo (ExTime = 4 ms) ele coloca em
//     MainPlanner->Movements[] quantos passos cada eixo deve andar naquela fatia.
//   * Este plugin lê essas fatias, converte para inteiros (guardando a fração) e manda ao
//     ESP32 pela serial. O ESP32 gera STEP/DIR com temporização de hardware.
//   * Jog e "Ref/Home" (sem chave de home) são gerados aqui mesmo, também como fatias.
//   * A posição real informada pelo ESP32 alimenta os DROs do Mach3.
//
// Baseado na interface de plugins do Mach3 (headers "MachIncludes" do Plugin Wizard
// de Edward Bryson / ArtSoft) e no plugin aberto step2mach (MIT, jarekkt/step2mach),
// que usa o mesmo modo EX_VMS.

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#include "Engine.h"
#include "rs274ngc.h"
#include "_TrajectoryControl.h"
#include "_Mach4View.h"

#include "SerialLink.h"

#define PLUGIN_NAME   "ESP32-Motion-v0.4.1"
#define SLICE_S       (EP_DEFAULT_SLICE_US / 1000000.0)   // 0,004 s
#define MAX_PULSE_HZ  45000      // limite do ESP32: (400 ticks/2 - 1) passos por 4 ms ~ 49,7 kHz
#define GCODE_AHEAD   125        // fatias à frente (PC + ESP32) durante G-code = 0,5 s
#define JOG_AHEAD     50         // fatias à frente durante jog = 0,2 s (latência de parada)

// ---------------------------------------------------------------------------------
// Ponteiros e funções que o Mach3 entrega ao plugin
// ---------------------------------------------------------------------------------
typedef void   (_cdecl *VoidShort)(short);
typedef int    (_cdecl *IntShort)(short);
typedef double (_cdecl *DoubleShort)(short);
typedef void   (_cdecl *VoidShortDouble)(short, double);
typedef bool   (_cdecl *BoolShort)(short);
typedef void   (_cdecl *VoidLPCSTR)(LPCTSTR);
typedef void   (_cdecl *VoidShortBool)(short, bool);

static VoidShort       DoButton;
static IntShort        GetMenuRange;
static DoubleShort     GetDRO;
static VoidShortDouble SetDRO;
static BoolShort       GetLED;
static VoidShortBool   SetLED;
static VoidLPCSTR      Code;

static TrajBuffer         *Engine;
static setup              *_setup;
static _TrajectoryControl *MainPlanner;
static _CMach4View        *MachView;
static char               *ProfileName;

// ---------------------------------------------------------------------------------
// Configuração (Esp32Motion.ini, na pasta PlugIns do Mach3)
// ---------------------------------------------------------------------------------
struct Settings {
    char  port[32]  = "AUTO";                // "AUTO" = procura o ESP32 em todas as portas COM
    char  lastPort[32] = "";                 // última porta onde o ESP32 foi encontrado
    DWORD baud      = 921600;
    int   motors    = 2;                     // quantos motores usar (1..6)
    int   axis[EP_MAX_AXES] = { 0, 1, 2, 3, 4, 5 };  // eixo do Mach3 de cada motor (0=X 1=Y 2=Z 3=A 4=B 5=C)
    int   enableInv = 1;          // ENABLE ativo em nível baixo (padrão da maioria dos drivers)
};
static Settings g_cfg;
static char     g_iniPath[MAX_PATH];

static void LoadSettings()
{
    HMODULE hm = NULL;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       (LPCSTR)&LoadSettings, &hm);
    GetModuleFileNameA(hm, g_iniPath, MAX_PATH);
    char *dot = strrchr(g_iniPath, '.');
    if (dot) strcpy_s(dot, g_iniPath + MAX_PATH - dot, ".ini");

    if (GetFileAttributesA(g_iniPath) == INVALID_FILE_ATTRIBUTES) {
        WritePrivateProfileStringA("ESP32", "Porta", "AUTO", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Baud", "921600", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motores", "2", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor1", "0", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor2", "1", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor3", "2", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor4", "3", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor5", "4", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor6", "5", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EnableInvertido", "1", g_iniPath);
    }
    GetPrivateProfileStringA("ESP32", "Porta", "AUTO", g_cfg.port, sizeof(g_cfg.port), g_iniPath);
    GetPrivateProfileStringA("ESP32", "UltimaPorta", "", g_cfg.lastPort, sizeof(g_cfg.lastPort), g_iniPath);
    if (g_cfg.port[0] == 0) strcpy_s(g_cfg.port, "AUTO");
    g_cfg.baud      = GetPrivateProfileIntA("ESP32", "Baud", 921600, g_iniPath);
    g_cfg.motors    = GetPrivateProfileIntA("ESP32", "Motores", 2, g_iniPath);
    if (g_cfg.motors < 1) g_cfg.motors = 1;
    if (g_cfg.motors > EP_MAX_AXES) g_cfg.motors = EP_MAX_AXES;
    for (int i = 0; i < EP_MAX_AXES; i++) {
        char key[16];
        _snprintf_s(key, sizeof(key), _TRUNCATE, "EixoMotor%d", i + 1);
        g_cfg.axis[i] = GetPrivateProfileIntA("ESP32", key, i, g_iniPath);
        if (g_cfg.axis[i] < 0 || g_cfg.axis[i] > 5) g_cfg.axis[i] = i;
    }
    g_cfg.enableInv = GetPrivateProfileIntA("ESP32", "EnableInvertido", 1, g_iniPath);
}

// ---------------------------------------------------------------------------------
// Estado do dispositivo
// ---------------------------------------------------------------------------------
static SerialLink g_link;
static bool   g_ready = false;
static bool   g_wasEstop = true;
static bool   g_linkOk = false;
static DWORD  g_lastOpenTry = 0;

static int    g_inMotion = 0;
static int    g_waitGcodeIdle = 0;
static int    g_n = 2;           // motores em uso = min(Motores do .ini, motores do ESP32)
static double g_fracAcc[EP_MAX_AXES];      // passos fracionários acumulados (G-code)
static long long g_fracSent[EP_MAX_AXES];

enum Seq { SEQ_IDLE, SEQ_WAIT_IDLE, SEQ_DWELL };
static Seq    g_seq = SEQ_IDLE;
static DWORD  g_dwellStart, g_dwellMs;

// Jog independente por motor (perfil trapezoidal gerado no PC).
// Cada seta do Mach3 liga o seu motor; soltar a seta desacelera só aquele motor.
// Ex.: seta para cima + seta para a direita -> Y e X andam juntos.
struct Jog {
    bool   active = false, stopping = false;
    int    machAxis = -1;
    int    sign = 1;
    int    pendingSign = 0;      // inversão pedida durante o movimento: para e volta
    double vmaxReq = 0;          // velocidade pedida para depois da inversão
    double vmax = 0, acc = 0, v = 0, frac = 0;
};
static Jog g_jogs[EP_MAX_AXES];

static bool AnyJog()
{
    for (int m = 0; m < EP_MAX_AXES; m++) if (g_jogs[m].active) return true;
    return false;
}

// ---------------------------------------------------------------------------------
// Textos: o código-fonte é UTF-8 (compilado com /utf-8). O Mach3 é um programa ANSI,
// então convertemos para a página de código do Windows (ex.: 1252) antes de mostrar.
// ---------------------------------------------------------------------------------
static void Utf8ToWide(const char *in, wchar_t *out, int outLen)
{
    if (!MultiByteToWideChar(CP_UTF8, 0, in, -1, out, outLen)) out[0] = 0;
    out[outLen - 1] = 0;
}

static void Utf8ToAnsi(const char *in, char *out, int outLen)
{
    wchar_t w[1024];
    Utf8ToWide(in, w, 1024);
    if (!WideCharToMultiByte(CP_ACP, 0, w, -1, out, outLen, "?", NULL)) out[0] = 0;
    out[outLen - 1] = 0;
}

static int MsgBox(const char *textUtf8, UINT type)
{
    wchar_t text[1024], title[64];
    Utf8ToWide(textUtf8, text, 1024);
    Utf8ToWide(PLUGIN_NAME, title, 64);
    return MessageBoxW(NULL, text, title, type);
}

// Mensagem na barra de status do Mach3 (texto em UTF-8)
static void SetMachError(const char *msg)
{
    wchar_t w[300];
    Utf8ToWide(msg, w, 300);
    OutputDebugStringW(w);
    OutputDebugStringW(L"\n");

    static char buf[300];
    Utf8ToAnsi(msg, buf, sizeof(buf));
    // a mensagem vai como comentário G-code "( ... )": parênteses internos
    // fechariam o comentário antes da hora, então viram colchetes
    for (char *c = buf; *c; c++) { if (*c == '(') *c = '['; else if (*c == ')') *c = ']'; }
    // Code() executa uma linha MDI; só usamos com a máquina parada para não
    // interferir num programa em execução.
    bool idle = Engine && Engine->TrajHead == Engine->TrajIndex && !g_inMotion;
    if (Code && idle) {
        char c[300];
        _snprintf_s(c, sizeof(c), _TRUNCATE, "(%s)", buf);   // comentário G-code = mensagem na barra de status
        Code(c);
    }
}

static int MotorOfMachAxis(int machAxis)
{
    for (int m = 0; m < g_n; m++) if (g_cfg.axis[m] == machAxis) return m;
    return -1;
}

static bool DeviceIdle()
{
    EspStatus s = g_link.Status();
    return g_link.Queued() == 0 && g_link.DeviceBuffered() == 0 && !(s.flags & EPF_MOVING);
}

static void CurrentMachPos(int32_t p[EP_MAX_AXES])
{
    for (int m = 0; m < EP_MAX_AXES; m++) p[m] = (m < g_n) ? Engine->Axis[g_cfg.axis[m]].Index : 0;
}

static void SendConfigAndSync()
{
    uint8_t stepInv = 0, dirInv = 0;
    for (int m = 0; m < g_n; m++) {
        if (Engine->Axis[g_cfg.axis[m]].StepNegate) stepInv |= (uint8_t)(1 << m);
        if (Engine->Axis[g_cfg.axis[m]].DirNegate)  dirInv  |= (uint8_t)(1 << m);
    }
    g_link.SendConfig(stepInv, dirInv, (uint8_t)g_cfg.enableInv, EP_DEFAULT_SLICE_US);
    int32_t p[EP_MAX_AXES];
    CurrentMachPos(p);
    g_link.SendSetPos(p, g_n);
}

static void ResetMotionState()
{
    g_link.ClearQueue();
    g_inMotion = 0;
    g_waitGcodeIdle = 0;
    for (int m = 0; m < EP_MAX_AXES; m++) { g_fracAcc[m] = 0; g_fracSent[m] = 0; }
    for (int m = 0; m < EP_MAX_AXES; m++) {
        if (g_jogs[m].active && g_jogs[m].machAxis >= 0) Engine->Axis[g_jogs[m].machAxis].Jogging = false;
        g_jogs[m] = Jog();
    }
    Engine->Jogging = false;
    MainPlanner->Jogging = false;
    Engine->Homing = false;
    Engine->DwellTime = 0;
    MainPlanner->SoftWait = 0;
}

static bool IsAuto() { return _stricmp(g_cfg.port, "AUTO") == 0; }

// ---- detecção automática (thread própria, não trava o Mach3) ----
static volatile LONG g_scanBusy = 0, g_scanDone = 0;
static char  g_scanFound[32];
static char  g_connectedPort[32];

static DWORD WINAPI ScanThread(LPVOID)
{
    char ports[64][32];
    int n = SerialLink::ListPorts(ports, 64);
    char found[32] = "";

    // tenta primeiro a última porta onde o ESP32 estava
    if (g_cfg.lastPort[0] && SerialLink::Probe(g_cfg.lastPort, g_cfg.baud, 1200))
        strcpy_s(found, g_cfg.lastPort);
    for (int i = 0; i < n && !found[0]; i++) {
        if (_stricmp(ports[i], g_cfg.lastPort) == 0) continue;
        if (SerialLink::Probe(ports[i], g_cfg.baud, 1200)) strcpy_s(found, ports[i]);
    }
    strcpy_s(g_scanFound, found);
    InterlockedExchange(&g_scanDone, 1);
    InterlockedExchange(&g_scanBusy, 0);
    return 0;
}

static void OpenAndInit(const char *port)
{
    g_n = g_cfg.motors;
    g_link.SetAxes(g_n);
    if (!g_link.Open(port, g_cfg.baud)) return;

    // espera o primeiro status (até 1,5 s: abrir a porta pode reiniciar o ESP32)
    for (int i = 0; i < 150 && !g_link.Status().valid; i++) Sleep(10);
    EspStatus st = g_link.Status();
    if (!st.valid) { g_link.Close(); return; }       // não é o ESP32 (ou não respondeu)

    strcpy_s(g_connectedPort, port);
    if (_stricmp(port, g_cfg.lastPort) != 0) {        // lembra para conectar mais rápido
        strcpy_s(g_cfg.lastPort, port);
        WritePrivateProfileStringA("ESP32", "UltimaPorta", port, g_iniPath);
    }
    if (st.axes >= 1 && st.axes < g_n) {
        char m[128];
        _snprintf_s(m, sizeof(m), _TRUNCATE, "ESP32 tem %d motor(es); usando %d [Motores=%d no .ini]", st.axes, st.axes, g_cfg.motors);
        SetMachError(m);
        g_n = st.axes;
    }
    g_link.SetAxes(g_n);
    SendConfigAndSync();
    if (!Engine->EStop) g_link.SendEnable(true);

    char m[96];
    _snprintf_s(m, sizeof(m), _TRUNCATE, "ESP32 conectado em %s - %d motores", port, g_n);
    SetMachError(m);
}

static void TryOpenLink()
{
    if (g_link.IsOpen()) return;

    if (!IsAuto()) {                                  // porta fixa no .ini
        if (GetTickCount() - g_lastOpenTry < 2000) return;
        g_lastOpenTry = GetTickCount();
        OpenAndInit(g_cfg.port);
        return;
    }

    // AUTO: resultado de uma varredura pronta?
    if (InterlockedCompareExchange(&g_scanDone, 0, 1) == 1) {
        if (g_scanFound[0]) OpenAndInit(g_scanFound);
        else SetMachError("ESP32 não encontrado em nenhuma porta COM - verifique o cabo USB e o driver");
        g_lastOpenTry = GetTickCount();
        return;
    }
    // senão, dispara uma nova varredura (no máximo a cada 3 s)
    if (g_scanBusy || GetTickCount() - g_lastOpenTry < 3000) return;
    g_lastOpenTry = GetTickCount();
    InterlockedExchange(&g_scanBusy, 1);
    HANDLE t = CreateThread(NULL, 0, ScanThread, NULL, 0, NULL);
    if (t) CloseHandle(t); else InterlockedExchange(&g_scanBusy, 0);
}

// ---------------------------------------------------------------------------------
// G-code: fatias do planejador do Mach3 -> fila serial
// ---------------------------------------------------------------------------------
static void PumpGcode()
{
    if (AnyJog()) return;

    if (Engine->TrajHead != Engine->TrajIndex) {
        while (Engine->TrajHead != Engine->TrajIndex) {
            if ((int)g_link.Queued() + g_link.DeviceBuffered() >= GCODE_AHEAD) break;
            int idx = Engine->TrajIndex;
            const GMoves &mv = MainPlanner->Movements[idx];
            const double e[6] = { mv.ex, mv.ey, mv.ez, mv.ea, mv.eb, mv.ec };
            Slice sl = {};
            for (int m = 0; m < g_n; m++) {
                g_fracAcc[m] += e[g_cfg.axis[m]];
                long long target = llround(g_fracAcc[m]);
                long long delta = target - g_fracSent[m];
                if (delta >  32000) delta =  32000;
                if (delta < -32000) delta = -32000;
                g_fracSent[m] += delta;
                sl.d[m] = (int16_t)delta;
            }
            g_link.QueueSlice(sl);
            Engine->DisplayLine = Engine->Trajectories[idx].ID;
            Engine->TrajIndex = (idx + 1) & 0xFFF;
            g_inMotion = 1;
        }
    } else if (g_inMotion && DeviceIdle()) {
        g_waitGcodeIdle = 1;        // programa parado no meio ou terminou
    }

    if (Engine->TrajHead == Engine->TrajIndex && MainPlanner->BufferEnding && g_inMotion)
        g_waitGcodeIdle = 1;
}

// ---------------------------------------------------------------------------------
// Jog: perfil trapezoidal gerado em fatias
// ---------------------------------------------------------------------------------
static void PumpJog()
{
    if (!AnyJog() && !Engine->Jogging) return;

    while ((int)g_link.Queued() + g_link.DeviceBuffered() < JOG_AHEAD) {
        Slice sl = {};
        bool moving = false;
        for (int m = 0; m < g_n; m++) {
            Jog &j = g_jogs[m];
            if (!j.active) continue;
            if (j.stopping) {
                j.v -= j.acc * SLICE_S;
                if (j.v <= 0) {
                    j.v = 0;
                    if (j.pendingSign) {            // inversão: chegou a zero, volta no outro sentido
                        j.sign = j.pendingSign;
                        j.vmax = j.vmaxReq;
                        j.pendingSign = 0;
                        j.stopping = false;
                    }
                }
            } else if (j.v < j.vmax) {
                j.v += j.acc * SLICE_S;
                if (j.v > j.vmax) j.v = j.vmax;
            }
            j.frac += j.v * SLICE_S;
            int n = (int)j.frac;
            j.frac -= n;
            sl.d[m] = (int16_t)(n * j.sign);
            if (j.v > 0) moving = true;
        }
        if (!moving) break;                         // todos parados: nada a enviar
        g_link.QueueSlice(sl);
    }

    // motores que já desaceleraram até zero saem do jog
    for (int m = 0; m < g_n; m++) {
        Jog &j = g_jogs[m];
        if (j.active && j.stopping && j.v <= 0 && !j.pendingSign) {
            Engine->Axis[j.machAxis].Jogging = false;
            j = Jog();
        }
    }

    // último motor parou e o ESP32 terminou os passos -> fim do jog para o Mach3
    if (!AnyJog() && DeviceIdle()) {
        Engine->Jogging = false;
        MainPlanner->Jogging = false;
        MainPlanner->ExternalStill = true;
        Engine->Sync = true;
        g_inMotion = 0;
    }
}

static void HandleSequences()
{
    if (g_waitGcodeIdle && DeviceIdle()) {
        g_waitGcodeIdle = 0;
        g_inMotion = 0;
        for (int m = 0; m < EP_MAX_AXES; m++) { g_fracAcc[m] = 0; g_fracSent[m] = 0; }
        MainPlanner->ExternalStill = true;    // diz ao Mach3 que o movimento terminou
    }

    switch (g_seq) {
    case SEQ_WAIT_IDLE:
        if (DeviceIdle()) {
            Engine->Sync = true;
            MainPlanner->ExternalStill = true;
            g_seq = SEQ_IDLE;
            g_inMotion = 0;
        }
        break;
    case SEQ_DWELL:
        if (GetTickCount() - g_dwellStart > g_dwellMs) { Engine->DwellTime = 0; g_seq = SEQ_IDLE; }
        break;
    default: break;
    }
}

// ---------------------------------------------------------------------------------
// Pontos de entrada do Mach3
// ---------------------------------------------------------------------------------
extern "C" {

__declspec(dllexport) void SetGetMenuRange(IntShort f)      { GetMenuRange = f; }
__declspec(dllexport) void SetDoButton(VoidShort f)         { DoButton = f; }
__declspec(dllexport) void SetSetDRO(VoidShortDouble f)     { SetDRO = f; }
__declspec(dllexport) void SetGetDRO(DoubleShort f)         { GetDRO = f; }
__declspec(dllexport) void SetGetLED(BoolShort f)           { GetLED = f; }
__declspec(dllexport) void SetSetLED(VoidShortBool f)       { SetLED = f; }
__declspec(dllexport) void SetCode(VoidLPCSTR f)            { Code = f; }

__declspec(dllexport) bool InitControl(void *oEngine, void *oSetup, void *oMainPlanner, void *oView)
{
    Engine      = (TrajBuffer *)oEngine;
    _setup      = (setup *)oSetup;
    MainPlanner = (_TrajectoryControl *)oMainPlanner;
    MachView    = (_CMach4View *)oView;

    // Somos um controlador de movimento externo (substitui a porta paralela).
    MachView->m_PrinterOn       = false;
    MainPlanner->ExBufferHi     = 450;
    MainPlanner->ExTime         = SLICE_S;
    MainPlanner->ExternalType   = EX_VMS;
    for (int i = 0; i < 7; i++) MainPlanner->ExternalPulseRates[i] = MAX_PULSE_HZ;
    return true;
}

__declspec(dllexport) char *SetProName(LPCSTR name)
{
    ProfileName = _strdup(name);
    return (char *)PLUGIN_NAME;
}

__declspec(dllexport) void PostInitControl()
{
    LoadSettings();
    g_ready = true;
    TryOpenLink();
}

__declspec(dllexport) void Config()
{
    LoadSettings();
    static const char *nomes = "XYZABC";
    char mapa[128] = "";
    for (int m = 0; m < g_cfg.motors; m++) {
        char t[24];
        _snprintf_s(t, sizeof(t), _TRUNCATE, "Motor %d = %c   ", m + 1, nomes[g_cfg.axis[m]]);
        strcat_s(mapa, t);
    }
    EspStatus st = g_link.Status();
    char msg[800];
    _snprintf_s(msg, sizeof(msg), _TRUNCATE,
        "ESP32 Motion (N motores STEP/DIR)\n\n"
        "Porta: %s%s%s   Baud: %lu\nMotores no .ini: %d   Motores no ESP32: %d\n%s\n"
        "Conexão: %s\n\n"
        "Inversão de STEP/DIR: use Config > Ports and Pins > Motor Outputs (Low Active).\n"
        "Velocidade/aceleração: Config > Motor Tuning.\n\n"
        "Abrir o arquivo de configuração (%s) para editar?",
        g_cfg.port, g_link.IsOpen() ? "  -> conectado em " : "", g_link.IsOpen() ? g_connectedPort : "",
        g_cfg.baud, g_cfg.motors, st.valid ? st.axes : 0, mapa,
        g_link.Connected() ? "OK" : "SEM COMUNICAÇÃO", g_iniPath);
    if (MsgBox(msg, MB_YESNO | MB_ICONINFORMATION) == IDYES) {
        ShellExecuteA(NULL, "open", "notepad.exe", g_iniPath, NULL, SW_SHOWNORMAL);
        MsgBox("Depois de salvar o arquivo, aperte RESET no Mach3 para reconectar.", MB_OK | MB_ICONINFORMATION);
    }
}

__declspec(dllexport) void StopPlug()
{
    g_ready = false;
    if (g_link.IsOpen()) { g_link.SendEnable(false); Sleep(20); }
    g_link.Close();
}

// Chamado ~10x por segundo pelo Mach3
__declspec(dllexport) void Update()
{
    if (!g_ready) return;
    TryOpenLink();

    // Posição real -> DROs
    EspStatus st = g_link.Status();
    if (st.valid)
        for (int m = 0; m < g_n && m < st.axes; m++) Engine->Axis[g_cfg.axis[m]].Index = st.pos[m];

    // Comunicação
    bool linkNow = g_link.Connected();
    // porta aberta mas o ESP32 sumiu (cabo desligado) há > 2 s: fecha para procurar de novo
    if (g_link.IsOpen() && !linkNow) {
        EspStatus s0 = g_link.Status();
        if (!s0.valid || GetTickCount() - s0.tick > 2000) g_link.Close();
    }
    if (!linkNow && !Engine->EStop) {
        Engine->EStop = true;
        SetMachError("ESP32: sem comunicação - verifique o cabo USB e a porta COM");
    }
    if (linkNow && !g_linkOk) SetMachError("ESP32 conectado");
    g_linkOk = linkNow;
    if (linkNow && g_link.AckLost() && !Engine->EStop) {
        Engine->EStop = true;            // pacote de movimento sem confirmação
        g_link.SendEstop();
        SetMachError("ESP32 não confirmou um pacote de movimento - E-stop");
    }
    if (linkNow && (st.flags & EPF_ESTOP) && !Engine->EStop) {
        Engine->EStop = true;            // ESP32 entrou em E-stop sozinho
        if (st.flags & EPF_WATCHDOG)     SetMachError("ESP32: watchdog - o PC ficou sem comunicar. Aperte RESET");
        else if (st.flags & EPF_SEQ_ERR) SetMachError("ESP32: faltou um pacote de movimento. Aperte RESET");
        else                             SetMachError("ESP32 em E-stop. Aperte RESET");
    }

    // E-stop
    if (Engine->EStop) {
        if (!g_wasEstop) { g_link.SendEstop(); ResetMotionState(); }
        g_wasEstop = true;
        return;
    }
    g_wasEstop = false;

    PumpGcode();
    PumpJog();
    HandleSequences();
}

__declspec(dllexport) void Notify(int id) { (void)id; }

__declspec(dllexport) void DoDwell(double time)
{
    if (!MainPlanner->DwellMilli) time *= 1000.0;
    g_dwellStart = GetTickCount();
    g_dwellMs = (DWORD)time;
    Engine->DwellTime = 1;
    g_seq = SEQ_DWELL;
}

// Botão RESET do Mach3 (também chamado depois de mudanças de configuração)
__declspec(dllexport) void Reset()
{
    LoadSettings();
    ResetMotionState();
    if (!g_link.IsOpen()) { g_lastOpenTry = 0; TryOpenLink(); }
    if (g_link.IsOpen()) {
        g_link.SendEstop();              // limpa buffer
        SendConfigAndSync();
        g_link.SendEnable(true);
    }
    g_seq = SEQ_WAIT_IDLE;
    g_inMotion = 1;
}

__declspec(dllexport) void JogOn(short axis, short dir, double speed)
{
    if (Engine->OffLine || Engine->EStop) return;
    // não mistura jog com G-code em execução
    if (Engine->TrajHead != Engine->TrajIndex || g_waitGcodeIdle) return;
    if (g_inMotion && !Engine->Jogging) return;
    if (g_seq != SEQ_IDLE) return;
    int motor = MotorOfMachAxis(axis);
    if (motor < 0) return;              // eixo não ligado ao ESP32

    double feed = MainPlanner->Velocities[axis];          // unidades/s
    if (speed != 0) feed = speed;
    else if (!(MachView->m_ShiftState && *MachView->m_ShiftState)) feed = feed * _setup->JogPercent / 100.0;
    double vmax = feed * MainPlanner->StepsPerAxis[axis];
    double acc  = MainPlanner->Acceleration[axis] * MainPlanner->StepsPerAxis[axis];
    if (vmax > MAX_PULSE_HZ) vmax = MAX_PULSE_HZ;
    if (vmax < 0) vmax = -vmax;
    if (acc <= 0) acc = vmax * 4;
    int sign = (dir == 0) ? 1 : -1;

    Jog &j = g_jogs[motor];
    if (j.active && j.v > 0 && j.sign != sign) {
        // ainda andando no sentido oposto: desacelera, para e inverte
        j.stopping = true;
        j.pendingSign = sign;
        j.vmaxReq = vmax;
        j.acc = acc;
    } else if (j.active) {
        // já ativo no mesmo sentido (ou parado): segue/retoma
        j.stopping = false;
        j.pendingSign = 0;
        j.sign = sign;
        j.vmax = vmax;
        j.acc = acc;
    } else {
        j = Jog();
        j.active   = true;
        j.machAxis = axis;
        j.sign     = sign;
        j.vmax     = vmax;
        j.acc      = acc;
    }

    MainPlanner->ExternalStill = false;
    MainPlanner->Jogging = true;
    Engine->Jogging = true;
    Engine->Axis[axis].Jogging = true;
    g_inMotion = 1;
}

// Solta a seta: só o motor desse eixo desacelera. Eixo inválido -> para todos.
__declspec(dllexport) void JogOff(short axis)
{
    int motor = (axis >= 0 && axis < 6) ? MotorOfMachAxis(axis) : -1;
    for (int m = 0; m < g_n; m++) {
        if (motor >= 0 && m != motor) continue;
        Jog &j = g_jogs[m];
        if (!j.active) continue;
        j.stopping = true;
        j.pendingSign = 0;
        Engine->Axis[j.machAxis].Dec = true;
    }
}

// Zera contadores dos eixos marcados em flags (bit0 = X ...)
__declspec(dllexport) void Purge(short flags)
{
    int32_t p[EP_MAX_AXES];
    CurrentMachPos(p);
    for (int m = 0; m < g_n; m++) if (flags & (1 << g_cfg.axis[m])) p[m] = 0;
    g_link.SendSetPos(p, g_n);
}

__declspec(dllexport) void Probe() {}

// Sem chaves de home (o ESP32 só tem saídas): "Ref" apenas define a posição de referência.
__declspec(dllexport) void Home(short axis)
{
    if (axis >= 0 && axis < 6) {
        Engine->Referenced[axis] = true;
        Engine->Axis[axis].Index = Engine->RefCounts[axis];
        int motor = MotorOfMachAxis(axis);
        if (motor >= 0 && DeviceIdle()) {
            int32_t p[EP_MAX_AXES];
            CurrentMachPos(p);
            g_link.SendSetPos(p, g_n);
        }
    }
    MainPlanner->SoftWait &= (0xFFFFFFFFFFFFFFFFULL ^ (1ULL << EXHOME));
    Engine->Homing = false;
    Engine->Sync = true;
    MainPlanner->ExternalStill = true;
}

} // extern "C"

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
