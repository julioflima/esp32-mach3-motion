// Messages.h - single global catalog of every text the user sees.
//
// Project standard:
//   * every text shown in Mach3 comes from THIS table (no loose strings in the code);
//   * English only, plain ASCII (no accents or other non-ASCII characters);
//   * status messages follow the format "ESP32: <what happened>[ - <what to do>]".
#pragma once

enum MsgId {
    MSG_CONNECTED,          // %s port, %d motors
    MSG_LINK_OK,
    MSG_NOT_FOUND,
    MSG_NO_LINK,
    MSG_MOTORS_LIMITED,     // %d motors on the ESP32, %d used, %d in the .ini
    MSG_ACK_LOST,
    MSG_WATCHDOG,
    MSG_SEQ_ERR,
    MSG_ESTOP,
    MSG_CFG_BODY,           // see Config() for the order of the arguments
    MSG_CFG_MOTOR,          // %d number, %c axis
    MSG_CFG_CONNECTED_ON,
    MSG_CFG_STATUS_OK,
    MSG_CFG_STATUS_NONE,
    MSG_CFG_SAVED,
    MSG_ESTOP_INPUT,
    MSG_LIMIT_TRIP,
    MSG_HOME_DONE,          // %c axis
    MSG_HOME_FAIL,          // %c axis
    MSG_NO_PROBE_INPUT,
    MSG_FW_NO_IO,
    MSG_NOT_FOUND_WIFI,
    MSG_WIFI_MANY,          // %s list "B2C3 router, 7F10 plasma"
    MSG_WIFI_NONE_FREE,
    MSG_PAIRED_NOT_FOUND,   // %s board ID
    MSG_PAIRED_OTHER,       // %s board ID, %s Mach3 ID it is paired with
    MSG_PAIRED,             // %s board ID, %s this Mach3 ID
    MSG_PAIR_CHANGED,
    MSG_COUNT
};

static const char *const MESSAGES[MSG_COUNT] = {
    /* MSG_CONNECTED        */ "ESP32: connected on %s - %d motors",
    /* MSG_LINK_OK          */ "ESP32: connected",
    /* MSG_NOT_FOUND        */ "ESP32: not found on USB or Wi-Fi - check the USB cable, driver or Wi-Fi setup",
    /* MSG_NO_LINK          */ "ESP32: no communication - check the USB cable or the Wi-Fi signal",
    /* MSG_MOTORS_LIMITED   */ "ESP32: has %d motor(s), using %d [Motors=%d in .ini]",
    /* MSG_ACK_LOST         */ "ESP32: motion packet not acknowledged - E-stop",
    /* MSG_WATCHDOG         */ "ESP32: watchdog, PC stopped communicating - press RESET",
    /* MSG_SEQ_ERR          */ "ESP32: motion packet lost - press RESET",
    /* MSG_ESTOP            */ "ESP32: in E-stop - press RESET",
    /* MSG_CFG_BODY: name, port, "connected on", connected port, baud, motors in .ini,
       motors on ESP32, motor map, link status, Mach3 name, Mach3 ID, paired ESP32, .ini path */
    "%s\n\n"
    "Port: %s%s%s   Baud: %lu   (AUTO = USB then Wi-Fi, WIFI, COMx or TCP:address)\n"
    "Motors in .ini: %d   Motors on ESP32: %d\n%s\n"
    "Link: %s\n"
    "This Mach3: %s [ID %s]   Paired ESP32: %s\n"
    "I/O: port 1 pins 1-4 = IN1-IN4 and OUT1-OUT4, MPG = port 1 pins 10 (A) and 11 (B)\n\n"
    "STEP/DIR inversion: Config > Ports and Pins > Motor Outputs (Low Active).\n"
    "Speed/acceleration: Config > Motor Tuning.\n\n"
    "Open the configuration file (%s) to edit it?",
    /* MSG_CFG_MOTOR        */ "Motor %d = %c   ",
    /* MSG_CFG_CONNECTED_ON */ "  -> connected on ",
    /* MSG_CFG_STATUS_OK    */ "OK",
    /* MSG_CFG_STATUS_NONE  */ "NO COMMUNICATION",
    /* MSG_CFG_SAVED        */ "After saving the file, press RESET in Mach3 to reconnect.",
    /* MSG_ESTOP_INPUT      */ "ESP32: E-stop input pressed - release it, then press RESET",
    /* MSG_LIMIT_TRIP       */ "ESP32: limit switch hit - press RESET and jog off the switch",
    /* MSG_HOME_DONE        */ "ESP32: %c axis homed",
    /* MSG_HOME_FAIL        */ "ESP32: %c axis homing failed - check the home switch and wiring",
    /* MSG_NO_PROBE_INPUT   */ "ESP32: no probe input - set Probe on port 1, pin 1-4 in Ports and Pins",
    /* MSG_FW_NO_IO         */ "ESP32: firmware without I/O support - update the ESP32 firmware",
    /* MSG_NOT_FOUND_WIFI   */ "ESP32: not found on the Wi-Fi network - check that the PC and the ESP32 are on the same network",
    /* MSG_WIFI_MANY        */ "ESP32: several free on Wi-Fi [%s] - pair one on its page or by USB, or set Port=WIFI:<id>",
    /* MSG_WIFI_NONE_FREE   */ "ESP32: found on Wi-Fi, but busy or paired with another Mach3 - pair it on its page or by USB",
    /* MSG_PAIRED_NOT_FOUND */ "ESP32: board %s not found on Wi-Fi - is it on and on the same network?",
    /* MSG_PAIRED_OTHER     */ "ESP32: board %s is paired with Mach3 %s - pair it with this Mach3 on its page or by USB",
    /* MSG_PAIRED           */ "ESP32: board %s paired with this Mach3 [%s]",
    /* MSG_PAIR_CHANGED     */ "ESP32: pairing changed on the board - machine stopped (E-stop)",
};
