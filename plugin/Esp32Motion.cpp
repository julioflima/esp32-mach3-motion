// Esp32Motion.cpp — Plugin de movimento externo para Mach3: 2 motores via ESP32 (USB serial).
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

#define PLUGIN_NAME   "ESP32-Motion-2eixos-v0.1"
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
    char  port[32]  = "COM3";
    DWORD baud      = 921600;
    int   axis[2]   = { 0, 1 };   // eixo do Mach3 para o motor 1 e motor 2 (0=X 1=Y 2=Z 3=A)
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
        WritePrivateProfileStringA("ESP32", "Porta", "COM3", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Baud", "921600", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor1", "0", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EixoMotor2", "1", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EnableInvertido", "1", g_iniPath);
    }
    GetPrivateProfileStringA("ESP32", "Porta", "COM3", g_cfg.port, sizeof(g_cfg.port), g_iniPath);
    g_cfg.baud      = GetPrivateProfileIntA("ESP32", "Baud", 921600, g_iniPath);
    g_cfg.axis[0]   = GetPrivateProfileIntA("ESP32", "EixoMotor1", 0, g_iniPath);
    g_cfg.axis[1]   = GetPrivateProfileIntA("ESP32", "EixoMotor2", 1, g_iniPath);
    g_cfg.enableInv = GetPrivateProfileIntA("ESP32", "EnableInvertido", 1, g_iniPath);
    for (int i = 0; i < 2; i++) if (g_cfg.axis[i] < 0 || g_cfg.axis[i] > 5) g_cfg.axis[i] = i;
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
static double g_fracAcc[2];      // passos fracionários acumulados (G-code)
static long long g_fracSent[2];

enum Seq { SEQ_IDLE, SEQ_WAIT_IDLE, SEQ_DWELL };
static Seq    g_seq = SEQ_IDLE;
static DWORD  g_dwellStart, g_dwellMs;

// Jog (perfil trapezoidal gerado no PC)
struct Jog {
    bool   active = false, stopping = false;
    int    motor = -1;           // 0 ou 1
    int    machAxis = -1;
    int    sign = 1;
    double vmax = 0, acc = 0, v = 0, frac = 0;
} g_jog;

static void SetMachError(const char *msg)
{
    // Mesmo método do step2mach: LastError é um CString interno do Mach3.
    static char buf[256];
    strncpy_s(buf, msg, _TRUNCATE);
    OutputDebugStringA(buf);
    OutputDebugStringA("\n");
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
    for (int m = 0; m < 2; m++) if (g_cfg.axis[m] == machAxis) return m;
    return -1;
}

static bool DeviceIdle()
{
    EspStatus s = g_link.Status();
    return g_link.Queued() == 0 && g_link.DeviceBuffered() == 0 && !(s.flags & EPF_MOVING);
}

static void SendConfigAndSync()
{
    uint8_t stepInv = 0, dirInv = 0;
    for (int m = 0; m < 2; m++) {
        if (Engine->Axis[g_cfg.axis[m]].StepNegate) stepInv |= (uint8_t)(1 << m);
        if (Engine->Axis[g_cfg.axis[m]].DirNegate)  dirInv  |= (uint8_t)(1 << m);
    }
    g_link.SendConfig(stepInv, dirInv, (uint8_t)g_cfg.enableInv, EP_DEFAULT_SLICE_US);
    g_link.SendSetPos(Engine->Axis[g_cfg.axis[0]].Index, Engine->Axis[g_cfg.axis[1]].Index);
}

static void ResetMotionState()
{
    g_link.ClearQueue();
    g_inMotion = 0;
    g_waitGcodeIdle = 0;
    for (int m = 0; m < 2; m++) { g_fracAcc[m] = 0; g_fracSent[m] = 0; }
    if (g_jog.active && g_jog.machAxis >= 0) Engine->Axis[g_jog.machAxis].Jogging = false;
    g_jog = Jog();
    Engine->Jogging = false;
    MainPlanner->Jogging = false;
    Engine->Homing = false;
    Engine->DwellTime = 0;
    MainPlanner->SoftWait = 0;
}

static void TryOpenLink()
{
    if (g_link.IsOpen()) return;
    if (GetTickCount() - g_lastOpenTry < 2000) return;
    g_lastOpenTry = GetTickCount();
    if (g_link.Open(g_cfg.port, g_cfg.baud)) {
        Sleep(50);
        SendConfigAndSync();
        if (!Engine->EStop) g_link.SendEnable(true);
    }
}

// ---------------------------------------------------------------------------------
// G-code: fatias do planejador do Mach3 -> fila serial
// ---------------------------------------------------------------------------------
static void PumpGcode()
{
    if (g_jog.active) return;

    if (Engine->TrajHead != Engine->TrajIndex) {
        while (Engine->TrajHead != Engine->TrajIndex) {
            if ((int)g_link.Queued() + g_link.DeviceBuffered() >= GCODE_AHEAD) break;
            int idx = Engine->TrajIndex;
            const GMoves &mv = MainPlanner->Movements[idx];
            const double e[6] = { mv.ex, mv.ey, mv.ez, mv.ea, mv.eb, mv.ec };
            int16_t d[2];
            for (int m = 0; m < 2; m++) {
                g_fracAcc[m] += e[g_cfg.axis[m]];
                long long target = llround(g_fracAcc[m]);
                long long delta = target - g_fracSent[m];
                if (delta >  32000) delta =  32000;
                if (delta < -32000) delta = -32000;
                g_fracSent[m] += delta;
                d[m] = (int16_t)delta;
            }
            g_link.QueueSlice(d[0], d[1]);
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
    if (!g_jog.active) return;

    while ((int)g_link.Queued() + g_link.DeviceBuffered() < JOG_AHEAD) {
        if (g_jog.stopping) {
            g_jog.v -= g_jog.acc * SLICE_S;
            if (g_jog.v <= 0) { g_jog.v = 0; break; }
        } else if (g_jog.v < g_jog.vmax) {
            g_jog.v += g_jog.acc * SLICE_S;
            if (g_jog.v > g_jog.vmax) g_jog.v = g_jog.vmax;
        }
        g_jog.frac += g_jog.v * SLICE_S;
        int n = (int)g_jog.frac;
        g_jog.frac -= n;
        int16_t d[2] = { 0, 0 };
        d[g_jog.motor] = (int16_t)(n * g_jog.sign);
        g_link.QueueSlice(d[0], d[1]);
    }

    if (g_jog.stopping && g_jog.v <= 0 && DeviceIdle()) {
        Engine->Axis[g_jog.machAxis].Jogging = false;
        Engine->Jogging = false;
        MainPlanner->Jogging = false;
        MainPlanner->ExternalStill = true;
        Engine->Sync = true;
        g_jog = Jog();
        g_inMotion = 0;
    }
}

static void HandleSequences()
{
    if (g_waitGcodeIdle && DeviceIdle()) {
        g_waitGcodeIdle = 0;
        g_inMotion = 0;
        for (int m = 0; m < 2; m++) { g_fracAcc[m] = 0; g_fracSent[m] = 0; }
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
    char msg[600];
    _snprintf_s(msg, sizeof(msg), _TRUNCATE,
        "ESP32 Motion (2 motores STEP/DIR)\n\n"
        "Porta: %s   Baud: %lu\nMotor 1 = eixo %d   Motor 2 = eixo %d (0=X 1=Y 2=Z 3=A)\n"
        "Conexão: %s\n\n"
        "Inversão de STEP/DIR: use Config > Ports and Pins > Motor Outputs (Low Active).\n"
        "Velocidade/aceleração: Config > Motor Tuning.\n\n"
        "Abrir o arquivo de configuração (%s) para editar?",
        g_cfg.port, g_cfg.baud, g_cfg.axis[0], g_cfg.axis[1],
        g_link.Connected() ? "OK" : "SEM COMUNICAÇÃO", g_iniPath);
    if (MessageBoxA(NULL, msg, PLUGIN_NAME, MB_YESNO | MB_ICONINFORMATION) == IDYES) {
        ShellExecuteA(NULL, "open", "notepad.exe", g_iniPath, NULL, SW_SHOWNORMAL);
        MessageBoxA(NULL, "Depois de salvar o arquivo, aperte RESET no Mach3 para reconectar.", PLUGIN_NAME, MB_OK);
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
    if (st.valid) {
        Engine->Axis[g_cfg.axis[0]].Index = st.pos[0];
        Engine->Axis[g_cfg.axis[1]].Index = st.pos[1];
    }

    // Comunicação
    bool linkNow = g_link.Connected();
    if (!linkNow && !Engine->EStop) {
        Engine->EStop = true;
        SetMachError("ESP32: sem comunicacao (verifique cabo USB / porta COM)");
    }
    if (linkNow && !g_linkOk) SetMachError("ESP32 conectado");
    g_linkOk = linkNow;
    if (linkNow && (st.flags & EPF_ESTOP) && !Engine->EStop) {
        Engine->EStop = true;            // ESP32 entrou em E-stop (ex.: perdeu o link)
        SetMachError("ESP32 em E-stop - aperte RESET");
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
    if (Engine->TrajHead != Engine->TrajIndex || g_waitGcodeIdle || g_inMotion) return;
    if (Engine->Jogging || g_jog.active || g_seq != SEQ_IDLE) return;
    int motor = MotorOfMachAxis(axis);
    if (motor < 0) return;              // eixo não ligado ao ESP32

    double feed = MainPlanner->Velocities[axis];          // unidades/s
    if (speed != 0) feed = speed;
    else if (!(MachView->m_ShiftState && *MachView->m_ShiftState)) feed = feed * _setup->JogPercent / 100.0;

    g_jog = Jog();
    g_jog.active   = true;
    g_jog.motor    = motor;
    g_jog.machAxis = axis;
    g_jog.sign     = (dir == 0) ? 1 : -1;
    g_jog.vmax     = feed * MainPlanner->StepsPerAxis[axis];
    g_jog.acc      = MainPlanner->Acceleration[axis] * MainPlanner->StepsPerAxis[axis];
    if (g_jog.vmax > MAX_PULSE_HZ) g_jog.vmax = MAX_PULSE_HZ;
    if (g_jog.acc <= 0) g_jog.acc = g_jog.vmax * 4;

    MainPlanner->ExternalStill = false;
    MainPlanner->Jogging = true;
    Engine->Jogging = true;
    Engine->Axis[axis].Jogging = true;
    g_inMotion = 1;
}

__declspec(dllexport) void JogOff(short axis)
{
    (void)axis;
    if (!g_jog.active) return;
    g_jog.stopping = true;
    Engine->Axis[g_jog.machAxis].Dec = true;
}

// Zera contadores dos eixos marcados em flags (bit0 = X ...)
__declspec(dllexport) void Purge(short flags)
{
    int32_t p[2];
    for (int m = 0; m < 2; m++)
        p[m] = (flags & (1 << g_cfg.axis[m])) ? 0 : Engine->Axis[g_cfg.axis[m]].Index;
    g_link.SendSetPos(p[0], p[1]);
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
            int32_t p[2] = { Engine->Axis[g_cfg.axis[0]].Index, Engine->Axis[g_cfg.axis[1]].Index };
            g_link.SendSetPos(p[0], p[1]);
        }
    }
    MainPlanner->SoftWait &= (0xFFFFFFFFFFFFFFFFULL ^ (1ULL << EXHOME));
    Engine->Homing = false;
    Engine->Sync = true;
    MainPlanner->ExternalStill = true;
}

} // extern "C"

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
