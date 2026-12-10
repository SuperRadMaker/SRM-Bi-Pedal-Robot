// Shared by the parts of the firmware.
#pragma once
#include <Print.h>
#include <stdint.h>

// True while a desktop panel is connected ("ui on"): every part then also prints its
// machine-readable "@" lines, which the panel reads. A plain serial monitor never sees them.
extern bool g_ui;

// New at every start of the board, so a panel can tell it restarted (in @boot, and in the
// answer to a panel's WiFi search).
extern uint32_t g_bootId;

// Everything the firmware says goes through this: to the USB port always, and to a panel over
// WiFi while one is connected that way (wifi_link.cpp). Only the loop task prints.
extern Print &con;
