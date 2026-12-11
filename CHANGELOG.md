# Changelog

Use sempre a DLL e o firmware **da mesma versão**.

## v0.4.2 — 11/12/2026
- **Padrão global de mensagens:** todos os textos que o usuário vê ficam num único catálogo (`plugin/Messages.h`), só ASCII (sem acentos), no formato `ESP32: <o que houve> - <o que fazer>`.
- Idioma padrão **inglês** (o mesmo do Mach3); português sem acentos opcional com `Idioma=PT` no `Esp32Motion.ini`.
- Nova ferramenta `tools/esp32_test.py` para testar o ESP32 sem o Mach3 (detecção AUTO, rampa, conferência da posição final).
- Firmware igual ao da v0.3.0.

## v0.4.1 — 11/12/2026
- Mensagens do Mach3 e janela de configuração em português correto, com acentos (antes os acentos podiam aparecer corrompidos, ex.: "ConexÃ£o").
- Corrigido: mensagens com parênteses fechavam o comentário G-code antes da hora na barra de status.
- Convenção do projeto: nomes no código em inglês; tudo que o usuário lê (mensagens, README, .ini, comentários) em português.
- Firmware igual ao da v0.3.0.

## v0.4.0 — 11/12/2026
- **Detecção automática do ESP32:** com `Porta=AUTO` (padrão) o plugin testa as portas COM em segundo plano (sem travar o Mach3), manda um HELLO e fica com a que responder como ESP32. A porta encontrada é guardada em `UltimaPorta=` e testada primeiro da próxima vez.
- Cabo desligado e religado: o plugin fecha a porta e procura o ESP32 de novo sozinho (aperte RESET para sair do E-stop).
- Firmware igual ao da v0.3.0 (protocolo compatível).

## v0.3.0 — 11/12/2026
- **Segurança de comunicação:** watchdog de 150 ms dentro da interrupção do ESP32; pacotes de movimento numerados (faltou um → E-stop); PC exige confirmação (ack) em 150 ms; nenhuma borda de STEP/DIR depois da falha; ENABLE desligado na interrupção; E-stop travado até o RESET.
- Inversão de níveis de STEP/DIR/ENABLE só com os motores desabilitados.
- **Jog independente por eixo:** várias setas ao mesmo tempo (diagonal); soltar uma seta para só aquele motor; inversão com rampa.
- **N motores (1 a 6):** `NUM_MOTORS` no firmware, `Motores=` e `EixoMotorN=` no `Esp32Motion.ini`.
- Protocolo com ressincronização após byte corrompido.

## v0.1 — 11/12/2026
- Primeira versão: 2 motores, modo de movimento externo EX_VMS do Mach3, protocolo serial com CRC, gerador de pulsos DDA a 100 kHz.
