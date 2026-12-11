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
#include <mmsystem.h>        // timeBeginPeriod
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

#define PLUGIN_NAME   "ESP32-Motion-v0.8"
// Timing (from Esp32Motion.ini, see LoadSettings):
//   SliceMs      Mach3 time slice (ExTime): 1, 2 or 4 ms. Shorter = finer path, more USB traffic.
//   BufferMs     motion kept ahead of the machine during G-code. A dedicated thread feeds the
//                ESP32 every 2 ms, so this can be small: it is the delay of Feed Hold / Stop.
//   JogBufferMs  the same while jogging (how long a motor keeps going after the key is released).
//   WifiBufferMs / WifiJogBufferMs  the same two values over Wi-Fi (larger: Wi-Fi delay spikes).
//   MaxStepRate  steps/s per axis reported to Mach3 (firmware at 200 kHz: up to ~99 kHz).
static double   SLICE_S       = 0.004;
static uint16_t g_sliceUs     = 4000;
static double   MAX_PULSE_HZ  = 95000;
static int      GCODE_AHEAD   = 20;     // slices
static int      JOG_AHEAD     = 10;     // slices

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
    char  port[64]  = "AUTO";                // AUTO = USB first, then Wi-Fi | COM5 | WIFI | TCP:<ip or name>
    char  lastPort[64] = "";                 // last port where the ESP32 was found
    DWORD baud      = 921600;
    int   motors    = 4;                     // number of motors to use (X Y Z A by default)
    int   axis[EP_MAX_AXES] = { 0, 1, 2, 3, 4, 5 };  // Mach3 axis of each motor (0=X 1=Y 2=Z 3=A 4=B 5=C)
    int   enableInv = 1;          // ENABLE active low (default for most drivers)
    int   pwmHz     = 1000;       // spindle PWM frequency (match the 0-10 V converter)
    int   filterUs  = 30;         // input filter: a change must last this long (10 us steps)
    int   sliceMs   = 4;
    int   bufferMs  = 80;
    int   jogBufferMs = 40;
    int   wifiBufferMs = 250;
    int   wifiJogBufferMs = 150;
    char  machId[EP_ID_MAX + 1] = "";        // ID of this Mach3 (pairing), created once
    char  machName[EP_ID_MAX + 1] = "";      // name shown on the board pages (default: computer name)
    char  pairedEsp[8] = "";                 // board ID of the paired ESP32 (e.g. B2C3)
    int   pairOnUsb = 1;                     // connecting by USB pairs the ESP32 with this Mach3
    int   maxRate   = 95000;
};
static Settings g_cfg;
static void ApplyAhead(bool wifi);
static bool g_onWifi = false;          // the current link is Wi-Fi (TCP)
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
        WritePrivateProfileStringA("ESP32", "Motors", "4", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor1Axis", "0", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor2Axis", "1", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor3Axis", "2", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor4Axis", "3", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor5Axis", "4", g_iniPath);
        WritePrivateProfileStringA("ESP32", "Motor6Axis", "5", g_iniPath);
        WritePrivateProfileStringA("ESP32", "EnableInverted", "1", g_iniPath);
        WritePrivateProfileStringA("ESP32", "SpindlePwmHz", "1000", g_iniPath);
        WritePrivateProfileStringA("ESP32", "InputFilterUs", "30", g_iniPath);
        WritePrivateProfileStringA("ESP32", "SliceMs", "4", g_iniPath);
        WritePrivateProfileStringA("ESP32", "BufferMs", "80", g_iniPath);
        WritePrivateProfileStringA("ESP32", "JogBufferMs", "40", g_iniPath);
        WritePrivateProfileStringA("ESP32", "WifiBufferMs", "250", g_iniPath);
        WritePrivateProfileStringA("ESP32", "WifiJogBufferMs", "150", g_iniPath);
        WritePrivateProfileStringA("ESP32", "MaxStepRate", "95000", g_iniPath);
    }
    GetPrivateProfileStringA("ESP32", "Port", "AUTO", g_cfg.port, sizeof(g_cfg.port), g_iniPath);
    GetPrivateProfileStringA("ESP32", "LastPort", "", g_cfg.lastPort, sizeof(g_cfg.lastPort), g_iniPath);
    if (g_cfg.port[0] == 0) strcpy_s(g_cfg.port, "AUTO");
    g_cfg.baud      = GetPrivateProfileIntA("ESP32", "Baud", 921600, g_iniPath);
    g_cfg.motors    = GetPrivateProfileIntA("ESP32", "Motors", 4, g_iniPath);
    if (g_cfg.motors < 1) g_cfg.motors = 1;
    if (g_cfg.motors > EP_MAX_AXES) g_cfg.motors = EP_MAX_AXES;
    for (int i = 0; i < EP_MAX_AXES; i++) {
        char key[16];
        _snprintf_s(key, sizeof(key), _TRUNCATE, "Motor%dAxis", i + 1);
        g_cfg.axis[i] = GetPrivateProfileIntA("ESP32", key, i, g_iniPath);
        if (g_cfg.axis[i] < 0 || g_cfg.axis[i] > 5) g_cfg.axis[i] = i;
    }
    g_cfg.enableInv = GetPrivateProfileIntA("ESP32", "EnableInverted", 1, g_iniPath);
    g_cfg.pwmHz     = GetPrivateProfileIntA("ESP32", "SpindlePwmHz", 1000, g_iniPath);
    g_cfg.filterUs  = GetPrivateProfileIntA("ESP32", "InputFilterUs", 30, g_iniPath);
    if (g_cfg.pwmHz < 50) g_cfg.pwmHz = 50;
    if (g_cfg.pwmHz > 20000) g_cfg.pwmHz = 20000;
    if (g_cfg.filterUs < 10) g_cfg.filterUs = 10;
    if (g_cfg.filterUs > 2550) g_cfg.filterUs = 2550;
    g_cfg.sliceMs     = GetPrivateProfileIntA("ESP32", "SliceMs", 4, g_iniPath);
    g_cfg.bufferMs    = GetPrivateProfileIntA("ESP32", "BufferMs", 80, g_iniPath);
    g_cfg.jogBufferMs = GetPrivateProfileIntA("ESP32", "JogBufferMs", 40, g_iniPath);
    g_cfg.maxRate     = GetPrivateProfileIntA("ESP32", "MaxStepRate", 95000, g_iniPath);
    if (g_cfg.sliceMs != 1 && g_cfg.sliceMs != 2) g_cfg.sliceMs = 4;
    if (g_cfg.bufferMs < 20) g_cfg.bufferMs = 20;
    if (g_cfg.bufferMs > 2000) g_cfg.bufferMs = 2000;
    if (g_cfg.jogBufferMs < 10) g_cfg.jogBufferMs = 10;
    if (g_cfg.jogBufferMs > 500) g_cfg.jogBufferMs = 500;
    // Mach3 ID: created the first time (computer name + 4 hex digits) and kept in the .ini
    GetPrivateProfileStringA("ESP32", "MachId", "", g_cfg.machId, sizeof(g_cfg.machId), g_iniPath);
    if (!g_cfg.machId[0]) {
        char pc[MAX_COMPUTERNAME_LENGTH + 1] = "MACH3";
        DWORD n = sizeof(pc);
        GetComputerNameA(pc, &n);
        char base[16] = "";
        int k = 0;
        for (int i = 0; pc[i] && k < 15; i++) {
            char c = pc[i];
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-')
                base[k++] = (char)((c >= 'a' && c <= 'z') ? c - 32 : c);
        }
        base[k] = 0;
        if (!base[0]) strcpy_s(base, "MACH3");
        // same pattern as the boards (ESP32-Motion-B2C3): end of this PC's network MAC address
        char mac[8] = "";
        if (!SerialLink::MacSuffix(mac)) {
            LARGE_INTEGER q;
            QueryPerformanceCounter(&q);
            _snprintf_s(mac, sizeof(mac), _TRUNCATE, "%04X", (unsigned)(q.LowPart ^ (q.LowPart >> 16) ^ GetCurrentProcessId()) & 0xFFFF);
        }
        _snprintf_s(g_cfg.machId, sizeof(g_cfg.machId), _TRUNCATE, "%s-%s", base, mac);
        WritePrivateProfileStringA("ESP32", "MachId", g_cfg.machId, g_iniPath);
    }
    GetPrivateProfileStringA("ESP32", "MachName", "", g_cfg.machName, sizeof(g_cfg.machName), g_iniPath);
    if (!g_cfg.machName[0]) {
        char pc[MAX_COMPUTERNAME_LENGTH + 1] = "Mach3";
        DWORD n = sizeof(pc);
        GetComputerNameA(pc, &n);
        strncpy_s(g_cfg.machName, pc, _TRUNCATE);
        WritePrivateProfileStringA("ESP32", "MachName", g_cfg.machName, g_iniPath);
    }
    for (char *c = g_cfg.machName; *c; c++) if (*c == ' ') *c = '-';   // one word (sent in the Wi-Fi search)
    GetPrivateProfileStringA("ESP32", "PairedEsp", "", g_cfg.pairedEsp, sizeof(g_cfg.pairedEsp), g_iniPath);
    g_cfg.pairOnUsb = GetPrivateProfileIntA("ESP32", "PairOnUsb", 1, g_iniPath);

    g_cfg.wifiBufferMs    = GetPrivateProfileIntA("ESP32", "WifiBufferMs", 250, g_iniPath);
    g_cfg.wifiJogBufferMs = GetPrivateProfileIntA("ESP32", "WifiJogBufferMs", 150, g_iniPath);
    if (g_cfg.wifiBufferMs < 100) g_cfg.wifiBufferMs = 100;
    if (g_cfg.wifiBufferMs > 2000) g_cfg.wifiBufferMs = 2000;
    if (g_cfg.wifiJogBufferMs < 50) g_cfg.wifiJogBufferMs = 50;
    if (g_cfg.wifiJogBufferMs > 1000) g_cfg.wifiJogBufferMs = 1000;
    if (g_cfg.maxRate < 1000) g_cfg.maxRate = 1000;
    if (g_cfg.maxRate > 99000) g_cfg.maxRate = 99000;

    // Slice length and max rate are given to Mach3 once (ExTime, ExternalPulseRates in
    // InitControl): they must not change while Mach3 runs, or speeds would be wrong.
    static bool timingLocked = false;
    if (!timingLocked && Engine) {
        g_sliceUs    = (uint16_t)(g_cfg.sliceMs * 1000);
        SLICE_S      = g_cfg.sliceMs / 1000.0;
        MAX_PULSE_HZ = g_cfg.maxRate;
        timingLocked = true;
    }
    ApplyAhead(g_onWifi);
}

// Motion kept ahead of the machine, for the link in use (Wi-Fi needs more).
static void ApplyAhead(bool wifi)
{
    int sliceMs = g_sliceUs / 1000;
    int g = wifi ? g_cfg.wifiBufferMs : g_cfg.bufferMs;
    int j = wifi ? g_cfg.wifiJogBufferMs : g_cfg.jogBufferMs;
    GCODE_AHEAD = (g + sliceMs - 1) / sliceMs;
    JOG_AHEAD   = (j + sliceMs - 1) / sliceMs;
    if (GCODE_AHEAD > EP_DEVICE_RING - 64) GCODE_AHEAD = EP_DEVICE_RING - 64;
    if (JOG_AHEAD > GCODE_AHEAD) JOG_AHEAD = GCODE_AHEAD;
}

// ---------------------------------------------------------------------------------
// Device state
// ---------------------------------------------------------------------------------
static SerialLink g_link;
static bool   g_ready = false;

// One lock for all plugin state: Mach3 calls (Update, Jog, Home, ...) and the pump thread.
// Re-entrant on the same thread, so Mach3 calling back into the plugin is safe.
static CRITICAL_SECTION g_mx;
struct Lock { Lock() { EnterCriticalSection(&g_mx); } ~Lock() { LeaveCriticalSection(&g_mx); } };
static HANDLE g_pumpThread = NULL;
static volatile bool g_pumpStop = false;
static bool   g_wasEstop = true;
static bool   g_linkOk = false;
static DWORD  g_lastOpenTry = 0;

static int    g_inMotion = 0;
static int    g_waitGcodeIdle = 0;
static int    g_n = 2;           // motors in use = min(Motors in .ini, motors on the ESP32)
static double g_fracAcc[EP_MAX_AXES];      // accumulated fractional steps (G-code)
static long long g_fracSent[EP_MAX_AXES];

enum Seq { SEQ_IDLE, SEQ_WAIT_IDLE, SEQ_DWELL };

// probing (G31) and homing with switches, both latched by the ESP32 interrupt
enum ProbeSt { PR_IDLE, PR_ACTIVE, PR_HIT };
static ProbeSt g_probe = PR_IDLE;
struct HomeRun { bool run = false; int axis = -1, motor = -1; DWORD t0 = 0; bool sawBusy = false; };
static HomeRun g_home;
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

// Highest step rate the connected ESP32 can produce with the current slice length.
static double DeviceMaxRate()
{
    IoStatus io = g_link.Io();
    double r = MAX_PULSE_HZ;
    if (io.tickHz) {
        double dev = ((io.tickHz * SLICE_S) / 2.0 - 1.0) / SLICE_S;
        if (dev < r) r = dev;
    } else if (r > 45000) {
        r = 45000;                     // firmware before 0.6.0 runs at 100 kHz
    }
    return r;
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

// ---------------------------------------------------------------------------------
// I/O (firmware >= 0.6.0). Mach3 Config > Ports and Pins, port 1:
//   Input Signals:  pins 1..4 = IN1..IN4  (limits, home, E-stop, probe, ...)
//   Output Signals: pins 1..4 = OUT1..OUT4 (spindle relay, flood, mist, ...)
//   Encoder/MPG's:  MPG A = pin 10, B = pin 11
// ---------------------------------------------------------------------------------
#define IO_PORT   1
#define MPG_PIN_A 10

struct IoCfg { uint8_t invert, estop, limit, debounce; uint16_t pwm; };
static IoCfg  g_ioSent;
static bool   g_ioSentValid = false;
static uint8_t  g_outSent = 0xFF;
static uint16_t g_dutySent = 0xFFFF;
static DWORD  g_outTick = 0, g_connectTick = 0;
static bool   g_mpgInit = false, g_ioWarned = false;
static int32_t g_mpgLastDev = 0, g_mpgAccum = 0;

// Input index (0..3) a Mach3 input signal is assigned to, or -1.
static int InputOf(int sig)
{
    const InputInfo &in = Engine->InSigs[sig];
    if (!in.Active || in.InPort != IO_PORT || in.InPin < 1 || in.InPin > 4) return -1;
    return in.InPin - 1;
}

static IoCfg ComputeIoCfg()
{
    IoCfg c = {};
    bool seen[4] = { false, false, false, false };
    for (int sig = 0; sig < nSigs; sig++) {
        int in = InputOf(sig);
        if (in < 0) continue;
        if (!seen[in]) { seen[in] = true; if (Engine->InSigs[sig].Negated) c.invert |= (uint8_t)(1 << in); }
        if (sig == EMERGENCY) c.estop |= (uint8_t)(1 << in);
        if (sig < 18 && sig % 3 != 2) c.limit |= (uint8_t)(1 << in);   // X+ X- (XHOME) Y+ Y- ...
    }
    c.debounce = (uint8_t)(g_cfg.filterUs / 10);
    c.pwm = (uint16_t)g_cfg.pwmHz;
    return c;
}

static bool SameIoCfg(const IoCfg &a, const IoCfg &b)
{
    return a.invert == b.invert && a.estop == b.estop && a.limit == b.limit && a.debounce == b.debounce && a.pwm == b.pwm;
}

static void SendIoCfg()
{
    g_ioSent = ComputeIoCfg();
    g_ioSentValid = true;
    g_link.SendIoConfig(g_ioSent.invert, g_ioSent.estop, g_ioSent.limit, g_ioSent.debounce, g_ioSent.pwm);
}

static bool AnyIoMapped()
{
    for (int sig = 0; sig < nSigs; sig++) if (InputOf(sig) >= 0) return true;
    for (int i = 0; i < nSigsOut; i++) {
        const OutputInfo &o = Engine->OutSigs[i];
        if (o.active && o.OutPort == IO_PORT && o.OutPin >= 1 && o.OutPin <= 4) return true;
    }
    return false;
}

// ESP32 inputs -> Mach3 input signals; MPG count -> Mach3 encoder.
static void PumpInputs()
{
    IoStatus io = g_link.Io();
    if (!io.valid) {
        if (!g_ioWarned && g_link.Connected() && GetTickCount() - g_connectTick > 3000 && AnyIoMapped()) {
            SetMachError(MSG_FW_NO_IO);
            g_ioWarned = true;
        }
        return;
    }
    uint8_t level = (uint8_t)(io.inputs ^ (g_ioSentValid ? g_ioSent.invert : 0));   // debounced, before inversion
    for (int sig = 0; sig < nSigs; sig++) {
        int in = InputOf(sig);
        if (in < 0) continue;
        bool on = ((level >> in) & 1) != 0;
        Engine->InSigs[sig].Activated = on ^ Engine->InSigs[sig].Negated;
    }
    if (!g_mpgInit) { g_mpgLastDev = io.mpg; g_mpgInit = true; }
    int32_t d = io.mpg - g_mpgLastDev;
    g_mpgLastDev = io.mpg;
    if (d > 4000 || d < -4000) d = 0;               // device restarted: never jump
    g_mpgAccum += d;
    for (int e = 0; e < 7; e++) {
        Encoder &en = Engine->Encoders[e];
        if (en.Active && en.APort == IO_PORT && en.APin == MPG_PIN_A) en.Count[0] = g_mpgAccum;
    }
}

// Mach3 output signals and spindle speed -> ESP32 (sent on change and every 0.5 s).
static void PumpOutputs()
{
    uint8_t bits = 0;
    for (int i = 0; i < nSigsOut; i++) {
        const OutputInfo &o = Engine->OutSigs[i];
        if (!o.active || o.OutPort != IO_PORT || o.OutPin < 1 || o.OutPin > 4) continue;
        if (o.Activated ^ o.Negated) bits |= (uint8_t)(1 << (o.OutPin - 1));
    }
    uint16_t duty = 0;
    if (!Engine->EStop && (Engine->SpindleCW || Engine->SpindleCCW)) {
        double r = MainPlanner->Spindle.ratio;
        if (r < 0) r = 0;
        if (r > 1) r = 1;
        duty = (uint16_t)(r * 1000.0 + 0.5);
    }
    if (bits != g_outSent || duty != g_dutySent || GetTickCount() - g_outTick > 500) {
        g_link.SendOutputs(bits, duty);
        g_outSent = bits;
        g_dutySent = duty;
        g_outTick = GetTickCount();
    }
}

static void FinishProbe()
{
    g_link.SendProbe(false, 0);
    g_probe = PR_IDLE;
    g_inMotion = 0;
    g_waitGcodeIdle = 0;
    for (int m = 0; m < EP_MAX_AXES; m++) { g_fracAcc[m] = 0; g_fracSent[m] = 0; }
    Engine->Sync = true;                    // Mach3 re-reads the positions
    MainPlanner->ExternalStill = true;
}

static void FinishHome()
{
    MainPlanner->SoftWait &= (0xFFFFFFFFFFFFFFFFULL ^ (1ULL << EXHOME));
    Engine->Homing = false;
    Engine->Sync = true;
    MainPlanner->ExternalStill = true;
    g_home = HomeRun();
}

static void SendConfigAndSync()
{
    uint8_t stepInv = 0, dirInv = 0;
    for (int m = 0; m < g_n; m++) {
        if (Engine->Axis[g_cfg.axis[m]].StepNegate) stepInv |= (uint8_t)(1 << m);
        if (Engine->Axis[g_cfg.axis[m]].DirNegate)  dirInv  |= (uint8_t)(1 << m);
    }
    g_link.SendConfig(stepInv, dirInv, (uint8_t)g_cfg.enableInv, g_sliceUs);
    SendIoCfg();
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
    if (g_home.run) g_link.SendHomeAbort();
    g_home = HomeRun();
    if (g_probe != PR_IDLE) g_link.SendProbe(false, 0);
    g_probe = PR_IDLE;
    Engine->Homing = false;
    Engine->DwellTime = 0;
    MainPlanner->SoftWait = 0;
}

static bool IsAuto() { return _stricmp(g_cfg.port, "AUTO") == 0; }
// Mach3 profile name (e.g. Mach3Mill), for the board pages
static const char *ProfileSafe()
{
    static char p[EP_ID_MAX + 1];
    p[0] = 0;
    if (ProfileName) strncpy_s(p, ProfileName, _TRUNCATE);
    for (char *c = p; *c; c++) if (*c == ' ') *c = '_';
    return p;
}

// "WIFI" = search Wi-Fi only; "WIFI:B2C3" = that board only
static bool IsWifiScan() { return _strnicmp(g_cfg.port, "WIFI", 4) == 0 && (g_cfg.port[4] == 0 || g_cfg.port[4] == ':'); }
static const char *WifiPick() { return (IsWifiScan() && g_cfg.port[4] == ':') ? g_cfg.port + 5 : ""; }

// ---- automatic detection (own thread, never blocks Mach3) ----
static volatile LONG g_scanBusy = 0, g_scanDone = 0;
static char  g_scanFound[64];
static MsgId g_scanMsg = MSG_NOT_FOUND;   // what to show when nothing was chosen
static char  g_scanArg[200];
static char  g_connectedPort[64];

static DWORD WINAPI ScanThread(LPVOID)
{
    char ports[64][32];
    char found[64] = "";
    bool usb = !IsWifiScan();          // AUTO: USB first, then Wi-Fi. WIFI: Wi-Fi only.
    MsgId msg = IsWifiScan() ? MSG_NOT_FOUND_WIFI : MSG_NOT_FOUND;
    char arg[200] = "";

    if (usb) {
        // the last COM port first, then every COM port (a cable is always "this" machine)
        if (g_cfg.lastPort[0] && !SerialLink::IsTcpName(g_cfg.lastPort) && SerialLink::Probe(g_cfg.lastPort, g_cfg.baud, 1200))
            strcpy_s(found, g_cfg.lastPort);
        int n = SerialLink::ListPorts(ports, 64);
        for (int i = 0; i < n && !found[0]; i++) {
            if (_stricmp(ports[i], g_cfg.lastPort) == 0) continue;
            if (SerialLink::Probe(ports[i], g_cfg.baud, 1200)) strcpy_s(found, ports[i]);
        }
    }
    if (!found[0]) {
        // Wi-Fi: which board may this Mach3 use?
        //  1. Port=WIFI:<id> or the paired board (PairedEsp): only that one;
        //  2. otherwise the only board that is free and not paired with another Mach3;
        //  3. several candidates: none (the user chooses: Port=WIFI:<id>, the board page or USB).
        static FoundEsp list[32];
        int n = SerialLink::Discover(list, 32, 1000, g_cfg.machId, g_cfg.machName, ProfileSafe());
        const char *want = WifiPick()[0] ? WifiPick() : g_cfg.pairedEsp;
        const char *pick = NULL;
        if (want[0]) {
            for (int i = 0; i < n && !pick; i++) if (_stricmp(list[i].chip, want) == 0) pick = list[i].port;
            if (!pick && n > 0) { msg = MSG_PAIRED_NOT_FOUND; strcpy_s(arg, want); }
        } else {
            int cand = 0, mine = -1, last = -1;
            for (int i = 0; i < n; i++) {
                bool free = !list[i].busy && (!list[i].paired[0] || _stricmp(list[i].paired, g_cfg.machId) == 0);
                if (!free) continue;
                cand++; last = i;
                if (_stricmp(list[i].paired, g_cfg.machId) == 0) mine = i;
                char one[48];
                _snprintf_s(one, sizeof(one), _TRUNCATE, "%s%s %s", arg[0] ? ", " : "", list[i].chip[0] ? list[i].chip : "?", list[i].name);
                strcat_s(arg, one);
            }
            if (mine >= 0) pick = list[mine].port;
            else if (cand == 1) pick = list[last].port;
            else if (cand > 1) msg = MSG_WIFI_MANY;
            else if (n > 0) { msg = MSG_WIFI_NONE_FREE; arg[0] = 0; }
        }
        if (pick && SerialLink::Probe(pick, g_cfg.baud, 1500)) strcpy_s(found, pick);
    }
    strcpy_s(g_scanFound, found);
    g_scanMsg = msg;
    strcpy_s(g_scanArg, arg);
    InterlockedExchange(&g_scanDone, 1);
    InterlockedExchange(&g_scanBusy, 0);
    return 0;
}

static void OpenAndInit(const char *port)
{
    g_n = g_cfg.motors;
    g_link.SetAxes(g_n);
    g_link.SetClientId(g_cfg.machId, g_cfg.machName, ProfileSafe());
    if (!g_link.Open(port, g_cfg.baud)) return;

    // wait for the first status (up to 1.5 s: opening the port may reset the ESP32)
    for (int i = 0; i < 150 && !g_link.Status().valid; i++) Sleep(10);
    EspStatus st = g_link.Status();
    if (!st.valid) { g_link.Close(); return; }       // not the ESP32 (or no answer)

    // identity and pairing (firmware >= 0.8.0 answers HELLO with INFO)
    for (int i = 0; i < 30 && (!g_link.Info().valid || !g_link.Io().valid); i++) Sleep(10);
    EspInfo inf = g_link.Info();
    if (g_link.IsTcp() && (g_link.Io().flags & EPIO_DENIED)) {
        SetMachError(MSG_PAIRED_OTHER, inf.chip, inf.paired);   // paired with another Mach3
        g_link.Close();
        return;
    }
    if (inf.valid && !g_link.IsTcp() && g_cfg.pairOnUsb && _stricmp(inf.paired, g_cfg.machId) != 0) {
        g_link.SendPair(g_cfg.machId);                         // the cable pairs this Mach3 with the board
        for (int i = 0; i < 30 && _stricmp(g_link.Info().paired, g_cfg.machId) != 0; i++) Sleep(10);
        inf = g_link.Info();
        if (_stricmp(inf.paired, g_cfg.machId) == 0) SetMachError(MSG_PAIRED, inf.chip, g_cfg.machId);
    }
    if (inf.valid && inf.chip[0] && _stricmp(inf.paired, g_cfg.machId) == 0 && _stricmp(inf.chip, g_cfg.pairedEsp) != 0) {
        strcpy_s(g_cfg.pairedEsp, inf.chip);
        WritePrivateProfileStringA("ESP32", "PairedEsp", inf.chip, g_iniPath);
    }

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
    g_onWifi = g_link.IsTcp();
    ApplyAhead(g_onWifi);
    g_mpgInit = false;
    g_ioWarned = false;
    g_connectTick = GetTickCount();
    g_outSent = 0xFF;
    SendConfigAndSync();
    if (!Engine->EStop) g_link.SendEnable(true);

    SetMachError(MSG_CONNECTED, port, g_n);
}

static void TryOpenLink()
{
    if (g_link.IsOpen()) return;

    if (!IsAuto() && !IsWifiScan()) {                 // fixed port in the .ini (COMx or TCP:...)
        if (GetTickCount() - g_lastOpenTry < 2000) return;
        g_lastOpenTry = GetTickCount();
        OpenAndInit(g_cfg.port);
        return;
    }

    // AUTO: is a finished scan result available?
    if (InterlockedCompareExchange(&g_scanDone, 0, 1) == 1) {
        if (g_scanFound[0]) OpenAndInit(g_scanFound);
        else SetMachError(g_scanMsg, g_scanArg);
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
    if (AnyJog() || g_home.run) return;
    if (g_probe == PR_HIT) { Engine->TrajIndex = Engine->TrajHead; return; }   // discard the rest of the G31 move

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

static void HandleProbeAndHome(const EspStatus &st)
{
    IoStatus io = g_link.Io();

    // probe touched: stop feeding Mach3 slices, wait for the ESP32 to stop, report the latched position
    if (g_probe == PR_ACTIVE && io.valid && (io.flags & EPIO_PROBE_HIT)) {
        Engine->TrajIndex = Engine->TrajHead;
        g_link.ClearQueue();
        g_probe = PR_HIT;
    }
    if (g_probe == PR_HIT && DeviceIdle()) {
        for (int m = 0; m < g_n; m++) Engine->Axis[g_cfg.axis[m]].DepthCount = io.probePos[m];
        FinishProbe();
    }

    if (!g_home.run) return;
    if (io.homeState == EP_HOME_SEEK || io.homeState == EP_HOME_BACKOFF) g_home.sawBusy = true;
    static const char *axisNames = "XYZABC";
    char ax = axisNames[g_home.axis];
    if (g_home.sawBusy && io.homeState == EP_HOME_DONE && DeviceIdle() && st.valid) {
        // the switch opened at io.homePos: that point becomes the axis reference (RefCounts)
        int32_t p[EP_MAX_AXES];
        for (int m = 0; m < EP_MAX_AXES; m++) p[m] = (m < g_n && m < st.axes) ? st.pos[m] : 0;
        p[g_home.motor] = st.pos[g_home.motor] - io.homePos + Engine->RefCounts[g_home.axis];
        g_link.SendSetPos(p, g_n);
        Engine->Axis[g_home.axis].Index = p[g_home.motor];
        Engine->Referenced[g_home.axis] = true;
        SetMachError(MSG_HOME_DONE, ax);
        FinishHome();
    } else if (io.homeState == EP_HOME_FAIL && (g_home.sawBusy || GetTickCount() - g_home.t0 > 300)) {
        SetMachError(MSG_HOME_FAIL, ax);
        FinishHome();
    } else if (!g_home.sawBusy && GetTickCount() - g_home.t0 > 2000) {
        SetMachError(MSG_HOME_FAIL, ax);           // the ESP32 did not start homing
        FinishHome();
    }
}

static void HandleSequences()
{
    if (g_waitGcodeIdle && DeviceIdle() && g_probe == PR_ACTIVE) {
        // G31 move ended without touching: the probe position is the end point
        for (int m = 0; m < g_n; m++) Engine->Axis[g_cfg.axis[m]].DepthCount = Engine->Axis[g_cfg.axis[m]].Index;
        FinishProbe();
    }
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
// Pump thread: feeds Mach3 slices and jog slices to the ESP32 every 2 ms. Mach3 only
// calls Update() ~10 times per second; with this thread the buffer ahead of the machine
// can be a few tens of ms instead of half a second, so Feed Hold, Stop and jog react
// almost like the parallel port.
// ---------------------------------------------------------------------------------
static DWORD WINAPI PumpThread(LPVOID)
{
    timeBeginPeriod(1);
    while (!g_pumpStop) {
        {
            Lock lock;
            if (g_ready && Engine && !Engine->EStop && g_link.Connected() && !g_home.run) {
                PumpGcode();
                PumpJog();
            }
        }
        Sleep(2);
    }
    timeEndPeriod(1);
    return 0;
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
    LoadSettings();                       // slice length and max step rate come from the .ini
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
    {
        Lock lock;
        LoadSettings();
        g_ready = true;
        TryOpenLink();
    }
    g_pumpStop = false;
    if (!g_pumpThread) {
        g_pumpThread = CreateThread(NULL, 0, PumpThread, NULL, 0, NULL);
        if (g_pumpThread) SetThreadPriority(g_pumpThread, THREAD_PRIORITY_HIGHEST);
    }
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
        g_link.Connected() ? T(MSG_CFG_STATUS_OK) : T(MSG_CFG_STATUS_NONE),
        g_cfg.machName, g_cfg.machId, g_cfg.pairedEsp[0] ? g_cfg.pairedEsp : "-", g_iniPath);
    if (MsgBox(msg, MB_YESNO | MB_ICONINFORMATION) == IDYES) {
        ShellExecuteA(NULL, "open", "notepad.exe", g_iniPath, NULL, SW_SHOWNORMAL);
        MsgBox(T(MSG_CFG_SAVED), MB_OK | MB_ICONINFORMATION);
    }
}

__declspec(dllexport) void StopPlug()
{
    g_pumpStop = true;
    if (g_pumpThread) { WaitForSingleObject(g_pumpThread, 1000); CloseHandle(g_pumpThread); g_pumpThread = NULL; }
    Lock lock;
    g_ready = false;
    if (g_link.IsOpen()) { g_link.SendEnable(false); Sleep(20); }
    g_link.Close();
}

// Called ~10 times per second by Mach3
__declspec(dllexport) void Update()
{
    Lock lock;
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
    if (linkNow) PumpInputs();
    if (linkNow && (st.flags & EPF_ESTOP) && !Engine->EStop) {
        Engine->EStop = true;            // the ESP32 entered E-stop on its own
        IoStatus io = g_link.Io();
        if (st.flags & EPF_WATCHDOG)     SetMachError(MSG_WATCHDOG);
        else if (st.flags & EPF_SEQ_ERR) SetMachError(MSG_SEQ_ERR);
        else if (io.flags & EPIO_PAIR_CHANGED) SetMachError(MSG_PAIR_CHANGED);
        else if ((st.flags & EPF_INPUT) && (io.flags & EPIO_ESTOP_INPUT)) SetMachError(MSG_ESTOP_INPUT);
        else if ((st.flags & EPF_INPUT) && (io.flags & EPIO_LIMIT_TRIP))  SetMachError(MSG_LIMIT_TRIP);
        else                             SetMachError(MSG_ESTOP);
    }
    if (linkNow) PumpOutputs();

    // E-stop
    if (Engine->EStop) {
        if (!g_wasEstop) { g_link.SendEstop(); ResetMotionState(); }
        g_wasEstop = true;
        // input roles changed in Ports and Pins: the ESP32 accepts them only while stopped
        if (linkNow) { IoCfg c = ComputeIoCfg(); if (!g_ioSentValid || !SameIoCfg(c, g_ioSent)) SendIoCfg(); }
        return;
    }
    g_wasEstop = false;

    HandleProbeAndHome(st);
    PumpGcode();
    PumpJog();
    HandleSequences();
}

__declspec(dllexport) void Notify(int id) { (void)id; }

__declspec(dllexport) void DoDwell(double time)
{
    Lock lock;
    if (!MainPlanner->DwellMilli) time *= 1000.0;
    g_dwellStart = GetTickCount();
    g_dwellMs = (DWORD)time;
    Engine->DwellTime = 1;
    g_seq = SEQ_DWELL;
}

// Mach3 RESET button (also called after configuration changes)
__declspec(dllexport) void Reset()
{
    Lock lock;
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
    Lock lock;
    if (Engine->OffLine || Engine->EStop) return;
    // never mix jog with a running G-code program
    if (Engine->TrajHead != Engine->TrajIndex || g_waitGcodeIdle) return;
    if (g_inMotion && !Engine->Jogging) return;
    if (g_seq != SEQ_IDLE || g_home.run || g_probe != PR_IDLE) return;
    int motor = MotorOfMachAxis(axis);
    if (motor < 0) return;              // axis not mapped to the ESP32

    double feed = MainPlanner->Velocities[axis];          // units/s
    if (speed != 0) feed = speed;
    else if (!(MachView->m_ShiftState && *MachView->m_ShiftState)) feed = feed * _setup->JogPercent / 100.0;
    double vmax = feed * MainPlanner->StepsPerAxis[axis];
    double acc  = MainPlanner->Acceleration[axis] * MainPlanner->StepsPerAxis[axis];
    if (vmax > DeviceMaxRate()) vmax = DeviceMaxRate();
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
    Lock lock;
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
    Lock lock;
    int32_t p[EP_MAX_AXES];
    CurrentMachPos(p);
    for (int m = 0; m < g_n; m++) if (flags & (1 << g_cfg.axis[m])) p[m] = 0;
    g_link.SendSetPos(p, g_n);
}

// G31: arm the ESP32 probe latch, then let Mach3 run the probing move.
__declspec(dllexport) void Probe()
{
    Lock lock;
    int in = InputOf(DIGITIZE);
    if (in >= 0 && g_link.Io().valid) g_link.SendProbe(true, (uint8_t)in);
    else SetMachError(MSG_NO_PROBE_INPUT);
    g_probe = PR_ACTIVE;
    MainPlanner->DoExternalProbe = true;    // Mach3 starts the G31 move
}

// Ref/Home. With a home switch on IN1..IN4 (Ports and Pins: X/Y/Z/A Home on port 1) the
// ESP32 seeks the switch at the Mach3 homing speed, backs off slowly and latches the exact
// position where it opens. Without a switch, "Ref" just sets the reference position.
__declspec(dllexport) void Home(short axis)
{
    Lock lock;
    int motor = (axis >= 0 && axis < 6) ? MotorOfMachAxis(axis) : -1;
    int in = (axis >= 0 && axis < 6) ? InputOf(axis * 3 + 2) : -1;     // XHOME, YHOME, ...
    if (motor >= 0 && in >= 0 && g_link.Io().valid && !Engine->EStop) {
        double spu = MainPlanner->StepsPerAxis[axis];
        double fast = MainPlanner->Velocities[axis] * MainPlanner->RefSpeed[axis] / 100.0 * spu;
        if (fast < 0) fast = -fast;
        if (fast > DeviceMaxRate()) fast = DeviceMaxRate();
        if (fast < 10) fast = 10;
        double slow = fast / 10.0;
        if (slow < 5) slow = 5;
        double acc = MainPlanner->Acceleration[axis] * spu;
        if (acc < 0) acc = -acc;
        if (acc > 4.0e9) acc = 4.0e9;
        int8_t dir = MainPlanner->AxisNegs[axis] ? 1 : -1;
        g_link.SendHome((uint8_t)motor, dir, (uint8_t)in, (uint16_t)fast, (uint16_t)slow, (uint32_t)acc, 0x7FFFFFFFu);
        g_home = HomeRun();
        g_home.run = true;
        g_home.axis = axis;
        g_home.motor = motor;
        g_home.t0 = GetTickCount();
        Engine->Homing = true;
        MainPlanner->ExternalStill = false;
        return;
    }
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
    FinishHome();
}

} // extern "C"

BOOL APIENTRY DllMain(HMODULE, DWORD reason, LPVOID)
{
    if (reason == DLL_PROCESS_ATTACH) InitializeCriticalSection(&g_mx);
    return TRUE;
}
