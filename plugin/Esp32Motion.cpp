// Esp32Motion.cpp - Mach3 external motion plugin: N motors (1 to 6) through an ESP32 (USB serial).
//
// How it works:
//   * Mach3 runs in EX_VMS mode: for every time slice (ExTime = 4 ms) it writes into
//     MainPlanner->Movements[] how many steps each axis must move in that slice.
//   * This plugin reads those slices, turns them into integers (keeping the fraction) and
//     sends them to the ESP32 over serial. The ESP32 generates STEP/DIR with hardware timing.
//   * Jog and "Ref/Home" (no home switches) are generated here as slices as well.
//   * The actual position reported by the ESP32 feeds the Mach3 DROs.
//
// Based on the Mach3 plugin interface ("MachIncludes" headers from the Plugin Wizard by
// Edward Bryson / ArtSoft) and on the open step2mach plugin (MIT, jarekkt/step2mach),
// which uses the same EX_VMS mode.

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
#include "Messages.h"
#include <stdarg.h>

#define PLUGIN_NAME   "ESP32-Motion-v0.5.0"
#define SLICE_S       (EP_DEFAULT_SLICE_US / 1000000.0)   // 0.004 s
#define MAX_PULSE_HZ  45000      // ESP32 limit: (400 ticks/2 - 1) steps per 4 ms ~ 49.7 kHz
#define GCODE_AHEAD   125        // slices ahead (PC + ESP32) during G-code = 0.5 s
#define JOG_AHEAD     50         // slices ahead during jog = 0.2 s (stop latency)

// ---------------------------------------------------------------------------------
// Pointers and functions handed to the plugin by Mach3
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
// Settings (Esp32Motion.ini, in the Mach3 PlugIns folder)
// ---------------------------------------------------------------------------------
struct Settings {
    char  port[32]  = "AUTO";                // "AUTO" = search all COM ports for the ESP32
    char  lastPort[32] = "";                 // last port where the ESP32 was found
    DWORD baud      = 921600;
    int   motors    = 2;                     // number of motors to use (1..6)
    int   axis[EP_MAX_AXES] = { 0, 1, 2, 3, 4, 5 };  // Mach3 axis of each motor (0=X 1=Y 2=Z 3=A 4=B 5=C)
    int   enableInv = 1;          // ENABLE active low (default for most drivers)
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
        WritePrivateProfileStringA("ESP32", "Port", "AUTO", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Baud", "921600", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motors", "2", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor1Axis", "0", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor2Axis", "1", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor3Axis", "2", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor4Axis", "3", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor5Axis", "4", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor6Axis", "5", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EnableInverted", "1", g_iniPath);
    }
    GetPrivateProfileStringA("ESP32", "Port", "AUTO", g_cfg.port, sizeof(g_cfg.port), g_iniPath);
    GetPrivateProfileStringA("ESP32", "LastPort", "", g_cfg.lastPort, sizeof(g_cfg.lastPort), g_iniPath);
    if (g_cfg.port[0] == 0) strcpy_s(g_cfg.port, "AUTO");
    g_cfg.baud      = GetPrivateProfileIntA("ESP32", "Baud", 921600, g_iniPath);
    g_cfg.motors    = GetPrivateProfileIntA("ESP32", "Motors", 2, g_iniPath);
    if (g_cfg.motors < 1) g_cfg.motors = 1;
    if (g_cfg.motors > EP_MAX_AXES) g_cfg.motors = EP_MAX_AXES;
    for (int i = 0; i < EP_MAX_AXES; i++) {
        char key[16];
        _snprintf_s(key, sizeof(key), _TRUNCATE, "Motor%dAxis", i + 1);
        g_cfg.axis[i] = GetPrivateProfileIntA("ESP32", key, i, g_iniPath);
        if (g_cfg.axis[i] < 0 || g_cfg.axis[i] > 5) g_cfg.axis[i] = i;
    }
    g_cfg.enableInv = GetPrivateProfileIntA("ESP32", "EnableInverted", 1, g_iniPath);
}

// ---------------------------------------------------------------------------------
// Device state
// ---------------------------------------------------------------------------------
static SerialLink g_link;
static bool   g_ready = false;
static bool   g_wasEstop = true;
static bool   g_linkOk = false;
static DWORD  g_lastOpenTry = 0;

static int    g_inMotion = 0;
static int    g_waitGcodeIdle = 0;
static int    g_n = 2;           // motors in use = min(Motors in .ini, motors on the ESP32)
static double g_fracAcc[EP_MAX_AXES];      // accumulated fractional steps (G-code)
static long long g_fracSent[EP_MAX_AXES];

enum Seq { SEQ_IDLE, SEQ_WAIT_IDLE, SEQ_DWELL };
static Seq    g_seq = SEQ_IDLE;
static DWORD  g_dwellStart, g_dwellMs;

// Independent jog per motor (trapezoidal profile generated on the PC).
// Each Mach3 arrow key starts its own motor; releasing it decelerates only that motor.
// E.g. up arrow + right arrow -> Y and X move together.
struct Jog {
    bool   active = false, stopping = false;
    int    machAxis = -1;
    int    sign = 1;
    int    pendingSign = 0;      // reversal requested while moving: stop, then go back
    double vmaxReq = 0;          // speed requested for after the reversal
    double vmax = 0, acc = 0, v = 0, frac = 0;
};
static Jog g_jogs[EP_MAX_AXES];

static bool AnyJog()
{
    for (int m = 0; m < EP_MAX_AXES; m++) if (g_jogs[m].active) return true;
    return false;
}

// ---------------------------------------------------------------------------------
// Texts: everything comes from the global catalog in Messages.h (English, ASCII only)
// ---------------------------------------------------------------------------------
static const char *T(MsgId id) { return MESSAGES[id]; }

static int MsgBox(const char *text, UINT type) { return MessageBoxA(NULL, text, PLUGIN_NAME, type); }

// Message on the Mach3 status bar, from the catalog (with printf arguments)
static void SetMachError(MsgId id, ...)
{
    static char buf[300];
    va_list ap;
    va_start(ap, id);
    _vsnprintf_s(buf, sizeof(buf), _TRUNCATE, T(id), ap);
    va_end(ap);
    OutputDebugStringA(buf);
    OutputDebugStringA("\n");

    // the message is sent as a G-code comment "( ... )": inner parentheses would
    // close the comment early, so they become brackets
    for (char *c = buf; *c; c++) { if (*c == '(') *c = '['; else if (*c == ')') *c = ']'; }
    // Code() runs an MDI line; only used while the machine is idle so it never
    // interferes with a running program.
    bool idle = Engine && Engine->TrajHead == Engine->TrajIndex && !g_inMotion;
    if (Code && idle) {
        char c[300];
        _snprintf_s(c, sizeof(c), _TRUNCATE, "(%s)", buf);   // G-code comment = status bar message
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

// ---- automatic detection (own thread, never blocks Mach3) ----
static volatile LONG g_scanBusy = 0, g_scanDone = 0;
static char  g_scanFound[32];
static char  g_connectedPort[32];

static DWORD WINAPI ScanThread(LPVOID)
{
    char ports[64][32];
    int n = SerialLink::ListPorts(ports, 64);
    char found[32] = "";

    // try the last known ESP32 port first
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

    // wait for the first status (up to 1.5 s: opening the port may reset the ESP32)
    for (int i = 0; i < 150 && !g_link.Status().valid; i++) Sleep(10);
    EspStatus st = g_link.Status();
    if (!st.valid) { g_link.Close(); return; }       // not the ESP32 (or no answer)

    strcpy_s(g_connectedPort, port);
    if (_stricmp(port, g_cfg.lastPort) != 0) {        // remember it for a faster connection
        strcpy_s(g_cfg.lastPort, port);
        WritePrivateProfileStringA("ESP32", "LastPort", port, g_iniPath);
    }
    if (st.axes >= 1 && st.axes < g_n) {
        SetMachError(MSG_MOTORS_LIMITED, st.axes, st.axes, g_cfg.motors);
        g_n = st.axes;
    }
    g_link.SetAxes(g_n);
    SendConfigAndSync();
    if (!Engine->EStop) g_link.SendEnable(true);

    SetMachError(MSG_CONNECTED, port, g_n);
}

static void TryOpenLink()
{
    if (g_link.IsOpen()) return;

    if (!IsAuto()) {                                  // fixed port in the .ini
        if (GetTickCount() - g_lastOpenTry < 2000) return;
        g_lastOpenTry = GetTickCount();
        OpenAndInit(g_cfg.port);
        return;
    }

    // AUTO: is a finished scan result available?
    if (InterlockedCompareExchange(&g_scanDone, 0, 1) == 1) {
        if (g_scanFound[0]) OpenAndInit(g_scanFound);
        else SetMachError(MSG_NOT_FOUND);
        g_lastOpenTry = GetTickCount();
        return;
    }
    // otherwise start a new scan (at most every 3 s)
    if (g_scanBusy || GetTickCount() - g_lastOpenTry < 3000) return;
    g_lastOpenTry = GetTickCount();
    InterlockedExchange(&g_scanBusy, 1);
    HANDLE t = CreateThread(NULL, 0, ScanThread, NULL, 0, NULL);
    if (t) CloseHandle(t); else InterlockedExchange(&g_scanBusy, 0);
}

// ---------------------------------------------------------------------------------
// G-code: Mach3 planner slices -> serial queue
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
        g_waitGcodeIdle = 1;        // program stopped midway or finished
    }

    if (Engine->TrajHead == Engine->TrajIndex && MainPlanner->BufferEnding && g_inMotion)
        g_waitGcodeIdle = 1;
}

// ---------------------------------------------------------------------------------
// Jog: trapezoidal profile generated as slices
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
                    if (j.pendingSign) {            // reversal: reached zero, go the other way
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
        if (!moving) break;                         // all stopped: nothing to send
        g_link.QueueSlice(sl);
    }

    // motors that decelerated to zero leave the jog
    for (int m = 0; m < g_n; m++) {
        Jog &j = g_jogs[m];
        if (j.active && j.stopping && j.v <= 0 && !j.pendingSign) {
            Engine->Axis[j.machAxis].Jogging = false;
            j = Jog();
        }
    }

    // last motor stopped and the ESP32 finished its steps -> jog is over for Mach3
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
        MainPlanner->ExternalStill = true;    // tell Mach3 the motion is complete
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
// Mach3 entry points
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

    // We are an external motion controller (replaces the parallel port).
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
    static const char *axisNames = "XYZABC";
    char map[160] = "";
    for (int m = 0; m < g_cfg.motors; m++) {
        char t[32];
        _snprintf_s(t, sizeof(t), _TRUNCATE, T(MSG_CFG_MOTOR), m + 1, axisNames[g_cfg.axis[m]]);
        strcat_s(map, t);
    }
    EspStatus st = g_link.Status();
    char msg[1024];
    _snprintf_s(msg, sizeof(msg), _TRUNCATE, T(MSG_CFG_BODY),
        PLUGIN_NAME,
        g_cfg.port, g_link.IsOpen() ? T(MSG_CFG_CONNECTED_ON) : "", g_link.IsOpen() ? g_connectedPort : "",
        g_cfg.baud, g_cfg.motors, st.valid ? st.axes : 0, map,
        g_link.Connected() ? T(MSG_CFG_STATUS_OK) : T(MSG_CFG_STATUS_NONE), g_iniPath);
    if (MsgBox(msg, MB_YESNO | MB_ICONINFORMATION) == IDYES) {
        ShellExecuteA(NULL, "open", "notepad.exe", g_iniPath, NULL, SW_SHOWNORMAL);
        MsgBox(T(MSG_CFG_SAVED), MB_OK | MB_ICONINFORMATION);
    }
}

__declspec(dllexport) void StopPlug()
{
    g_ready = false;
    if (g_link.IsOpen()) { g_link.SendEnable(false); Sleep(20); }
    g_link.Close();
}

// Called ~10 times per second by Mach3
__declspec(dllexport) void Update()
{
    if (!g_ready) return;
    TryOpenLink();

    // Actual position -> DROs
    EspStatus st = g_link.Status();
    if (st.valid)
        for (int m = 0; m < g_n && m < st.axes; m++) Engine->Axis[g_cfg.axis[m]].Index = st.pos[m];

    // Communication
    bool linkNow = g_link.Connected();
    // port open but the ESP32 is gone (cable unplugged) for > 2 s: close it and search again
    if (g_link.IsOpen() && !linkNow) {
        EspStatus s0 = g_link.Status();
        if (!s0.valid || GetTickCount() - s0.tick > 2000) g_link.Close();
    }
    if (!linkNow && !Engine->EStop) {
        Engine->EStop = true;
        SetMachError(MSG_NO_LINK);
    }
    if (linkNow && !g_linkOk) SetMachError(MSG_LINK_OK);
    g_linkOk = linkNow;
    if (linkNow && g_link.AckLost() && !Engine->EStop) {
        Engine->EStop = true;            // motion packet not acknowledged
        g_link.SendEstop();
        SetMachError(MSG_ACK_LOST);
    }
    if (linkNow && (st.flags & EPF_ESTOP) && !Engine->EStop) {
        Engine->EStop = true;            // the ESP32 entered E-stop on its own
        if (st.flags & EPF_WATCHDOG)     SetMachError(MSG_WATCHDOG);
        else if (st.flags & EPF_SEQ_ERR) SetMachError(MSG_SEQ_ERR);
        else                             SetMachError(MSG_ESTOP);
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

// Mach3 RESET button (also called after configuration changes)
__declspec(dllexport) void Reset()
{
    LoadSettings();
    ResetMotionState();
    if (!g_link.IsOpen()) { g_lastOpenTry = 0; TryOpenLink(); }
    if (g_link.IsOpen()) {
        g_link.SendEstop();              // flush the buffer
        SendConfigAndSync();
        g_link.SendEnable(true);
    }
    g_seq = SEQ_WAIT_IDLE;
    g_inMotion = 1;
}

__declspec(dllexport) void JogOn(short axis, short dir, double speed)
{
    if (Engine->OffLine || Engine->EStop) return;
    // never mix jog with a running G-code program
    if (Engine->TrajHead != Engine->TrajIndex || g_waitGcodeIdle) return;
    if (g_inMotion && !Engine->Jogging) return;
    if (g_seq != SEQ_IDLE) return;
    int motor = MotorOfMachAxis(axis);
    if (motor < 0) return;              // axis not mapped to the ESP32

    double feed = MainPlanner->Velocities[axis];          // units/s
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
        // still moving the other way: decelerate, stop and reverse
        j.stopping = true;
        j.pendingSign = sign;
        j.vmaxReq = vmax;
        j.acc = acc;
    } else if (j.active) {
        // already active in the same direction (or stopped): keep going/resume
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

// Arrow released: only that axis motor decelerates. Invalid axis -> stop all.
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

// Zeroes the counters of the axes flagged in flags (bit0 = X ...)
__declspec(dllexport) void Purge(short flags)
{
    int32_t p[EP_MAX_AXES];
    CurrentMachPos(p);
    for (int m = 0; m < g_n; m++) if (flags & (1 << g_cfg.axis[m])) p[m] = 0;
    g_link.SendSetPos(p, g_n);
}

__declspec(dllexport) void Probe() {}

// No home switches (the ESP32 only has outputs): "Ref" just sets the reference position.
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
