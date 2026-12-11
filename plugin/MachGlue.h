// MachGlue.h — ÚNICO ponto que toca nas estruturas internas do Mach3.
// Todo o resto do plugin conversa com o Mach3 só através destas funções.
// Se algum nome de campo divergir da versão do SDK que você tiver,
// é só ajustar MachGlue.cpp — o resto não muda.
#pragma once
#include <stdint.h>

void Mach_Attach(void *engine, void *setup, void *planner, void *view);

// Liga o modo "controlador de movimento externo" (o Mach3 para de gerar
// pulsos na porta paralela e passa a entregar a trajetória ao plugin).
void Mach_EnableExternalMotion(int kernelHz);

// Lê o próximo ponto da trajetória (posição absoluta em passos, por eixo).
// Retorna false quando não há mais pontos no momento.
bool Mach_PopTrajectoryPoint(int32_t pos[2]);

// Informa ao Mach3 a posição real (DROs) e se a máquina está parada.
void Mach_ReportPosition(const int32_t pos[2]);
void Mach_SetStill(bool still);

bool Mach_IsEStop();
void Mach_RaiseEStop(const char *why);
void Mach_Message(const char *msg);

// Índices de eixo do Mach3 usados para os dois motores (0=X,1=Y,2=Z,3=A...)
extern int g_machAxis[2];
