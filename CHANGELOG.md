# Changelog

Use sempre a DLL e o firmware **da mesma versão**.

## v0.3.0 — 11/12/2026
- **Segurança de comunicação:** watchdog de 150 ms dentro da interrupção do ESP32; pacotes de movimento numerados (faltou um → E-stop); PC exige confirmação (ack) em 150 ms; nenhuma borda de STEP/DIR depois da falha; ENABLE desligado na interrupção; E-stop travado até o RESET.
- Inversão de níveis de STEP/DIR/ENABLE só com os motores desabilitados.
- **Jog independente por eixo:** várias setas ao mesmo tempo (diagonal); soltar uma seta para só aquele motor; inversão com rampa.
- **N motores (1 a 6):** `NUM_MOTORS` no firmware, `Motores=` e `EixoMotorN=` no `Esp32Motion.ini`.
- Protocolo com ressincronização após byte corrompido.

## v0.1 — 11/12/2026
- Primeira versão: 2 motores, modo de movimento externo EX_VMS do Mach3, protocolo serial com CRC, gerador de pulsos DDA a 100 kHz.
