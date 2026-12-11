// Messages.h — catálogo único (global) de todos os textos que o usuário vê.
//
// Padrão do projeto:
//   * todo texto exibido no Mach3 vem DESTA tabela (nada de texto solto no código);
//   * somente ASCII, sem acentos (o Mach3 é um programa ANSI; assim nada sai corrompido);
//   * idioma padrão: inglês (EN), o mesmo do Mach3; português (PT) opcional,
//     escolhido no Esp32Motion.ini com  Idioma=EN  ou  Idioma=PT;
//   * formato das mensagens de status: "ESP32: <o que houve>[ - <o que fazer>]".
//
// Para adicionar um idioma: acrescente uma coluna em LANG_COUNT e na tabela.
#pragma once

enum Lang { LANG_EN = 0, LANG_PT = 1, LANG_COUNT };

enum MsgId {
    MSG_CONNECTED,          // %s porta, %d motores
    MSG_LINK_OK,
    MSG_NOT_FOUND,
    MSG_NO_LINK,
    MSG_MOTORS_LIMITED,     // %d motores no ESP32, %d usados, %d no .ini
    MSG_ACK_LOST,
    MSG_WATCHDOG,
    MSG_SEQ_ERR,
    MSG_ESTOP,
    MSG_CFG_BODY,           // ver Config() para a ordem dos %
    MSG_CFG_MOTOR,          // %d numero, %c eixo
    MSG_CFG_CONNECTED_ON,
    MSG_CFG_STATUS_OK,
    MSG_CFG_STATUS_NONE,
    MSG_CFG_SAVED,
    MSG_COUNT
};

static const char *const MESSAGES[MSG_COUNT][LANG_COUNT] = {
    /* MSG_CONNECTED */
    { "ESP32: connected on %s - %d motors",
      "ESP32: conectado em %s - %d motores" },
    /* MSG_LINK_OK */
    { "ESP32: connected",
      "ESP32: conectado" },
    /* MSG_NOT_FOUND */
    { "ESP32: not found on any COM port - check the USB cable and driver",
      "ESP32: nao encontrado em nenhuma porta COM - verifique o cabo USB e o driver" },
    /* MSG_NO_LINK */
    { "ESP32: no communication - check the USB cable and COM port",
      "ESP32: sem comunicacao - verifique o cabo USB e a porta COM" },
    /* MSG_MOTORS_LIMITED */
    { "ESP32: has %d motor(s), using %d [Motors=%d in .ini]",
      "ESP32: tem %d motor(es), usando %d [Motores=%d no .ini]" },
    /* MSG_ACK_LOST */
    { "ESP32: motion packet not acknowledged - E-stop",
      "ESP32: pacote de movimento sem confirmacao - E-stop" },
    /* MSG_WATCHDOG */
    { "ESP32: watchdog, PC stopped communicating - press RESET",
      "ESP32: watchdog, o PC parou de comunicar - aperte RESET" },
    /* MSG_SEQ_ERR */
    { "ESP32: motion packet lost - press RESET",
      "ESP32: pacote de movimento perdido - aperte RESET" },
    /* MSG_ESTOP */
    { "ESP32: in E-stop - press RESET",
      "ESP32: em E-stop - aperte RESET" },
    /* MSG_CFG_BODY: nome, porta, conectado-em, porta-conectada, baud, motores .ini, motores ESP32, mapa, status, caminho .ini */
    { "%s\n\n"
      "Port: %s%s%s   Baud: %lu\n"
      "Motors in .ini: %d   Motors in ESP32: %d\n%s\n"
      "Link: %s\n\n"
      "STEP/DIR inversion: Config > Ports and Pins > Motor Outputs (Low Active).\n"
      "Speed/acceleration: Config > Motor Tuning.\n\n"
      "Open the configuration file (%s) to edit it?",
      "%s\n\n"
      "Porta: %s%s%s   Baud: %lu\n"
      "Motores no .ini: %d   Motores no ESP32: %d\n%s\n"
      "Conexao: %s\n\n"
      "Inversao de STEP/DIR: Config > Ports and Pins > Motor Outputs (Low Active).\n"
      "Velocidade/aceleracao: Config > Motor Tuning.\n\n"
      "Abrir o arquivo de configuracao (%s) para editar?" },
    /* MSG_CFG_MOTOR */
    { "Motor %d = %c   ",
      "Motor %d = %c   " },
    /* MSG_CFG_CONNECTED_ON */
    { "  -> connected on ",
      "  -> conectado em " },
    /* MSG_CFG_STATUS_OK */
    { "OK",
      "OK" },
    /* MSG_CFG_STATUS_NONE */
    { "NO COMMUNICATION",
      "SEM COMUNICACAO" },
    /* MSG_CFG_SAVED */
    { "After saving the file, press RESET in Mach3 to reconnect.",
      "Depois de salvar o arquivo, aperte RESET no Mach3 para reconectar." },
};
