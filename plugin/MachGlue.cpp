// MachGlue.cpp — acesso às estruturas do Mach3 (requer o Mach3 Plugin SDK).
//
// Os headers abaixo vêm do "Mach3 Plugin SDK / PluginProto" da ArtSoft
// (machsupport.com). Copie-os para plugin/sdk/ antes de compilar.
// Nomes usados (modo de movimento externo, mesmo esquema de placas USB
// como a RnR/"Mach3 USB Interface", SmoothStepper e ncPod):
//   MainPlanner->ExternalType          tipo de dispositivo externo (EX_DDA)
//   MainPlanner->ExternalPulseRates[]  frequência do kernel informada ao Mach
//   MainPlanner->ExternalStill         true = movimento externo concluído
//   Engine->Trajectories[i].Points[ax] posição absoluta em passos a cada tick
//   Engine->TrajHead / Engine->TrajIndex  cabeça (Mach escreve) / cauda (plugin lê)
//   Engine->Axis[ax].Index             contador de posição exibido nos DROs
//   Engine->EStop                      estado de emergência
// >>> Confira estes nomes contra Engine.h / TrajectoryControl.h da sua cópia
//     do SDK; versões antigas mudam detalhes (ex.: tamanho do buffer). <<<
#include "stdafx.h"
#include "MachGlue.h"
#include "sdk/Engine.h"
#include "sdk/TrajectoryControl.h"
#include "sdk/Mach4View.h"
#include "sdk/rs274ngc.h"

static TEngine            *Engine      = nullptr;
static TrajectoryControl  *MainPlanner = nullptr;
static CMach4View         *MachView    = nullptr;
static setup              *_setup      = nullptr;

int g_machAxis[2] = { 0, 1 };   // X e Y por padrão

#ifndef TRAJ_MASK
#define TRAJ_MASK 0xFFF          // buffer circular de 4096 pontos no Mach3 R3.043
#endif

void Mach_Attach(void *engine, void *setupPtr, void *planner, void *view)
{
    Engine      = (TEngine *)engine;
    _setup      = (setup *)setupPtr;
    MainPlanner = (TrajectoryControl *)planner;
    MachView    = (CMach4View *)view;
}

void Mach_EnableExternalMotion(int kernelHz)
{
    if (!MainPlanner) return;
    MainPlanner->ExternalType = EX_DDA;
    for (int i = 0; i < 6; i++) MainPlanner->ExternalPulseRates[i] = kernelHz;
    MainPlanner->ExternalStill = true;
}

bool Mach_PopTrajectoryPoint(int32_t pos[2])
{
    if (!Engine) return false;
    int idx = Engine->TrajIndex;
    if (idx == Engine->TrajHead) return false;
    for (int a = 0; a < 2; a++)
        pos[a] = (int32_t)Engine->Trajectories[idx].Points[g_machAxis[a]];
    Engine->TrajIndex = (idx + 1) & TRAJ_MASK;
    return true;
}

void Mach_ReportPosition(const int32_t pos[2])
{
    if (!Engine) return;
    for (int a = 0; a < 2; a++) Engine->Axis[g_machAxis[a]].Index = pos[a];
}

void Mach_SetStill(bool still)
{
    if (MainPlanner) MainPlanner->ExternalStill = still;
}

bool Mach_IsEStop()
{
    return Engine ? (Engine->EStop != 0) : true;
}

void Mach_RaiseEStop(const char *why)
{
    if (Engine) Engine->EStop = true;
    Mach_Message(why);
}

void Mach_Message(const char *msg)
{
    if (MachView) MachView->m_PrinterOn = false;   // evita lixo na impressão de status
    // Exibe na barra de status do Mach3
    if (Engine) strncpy_s(Engine->LastError, msg, _TRUNCATE);
}
