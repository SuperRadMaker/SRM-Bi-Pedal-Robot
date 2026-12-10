// The command line over WiFi, so the robot can walk with no USB cable pulling on it.
//
// The board joins the network (2.4 GHz) whose name and password were sent to it over USB
// ("wifi set", kept in flash, namespace "wifi"; nothing is compiled in), then waits for a client
// (the desktop panel, or any TCP client such as netcat) on TCP port 3333. There is no login on
// this port: anyone on the same network can send the robot commands, so use a network you trust. The
// protocol is the same lines as on USB: commands in, "@" lines and text out. On UDP port 3334 it
// answers "biped?" with "biped_suite <ip> <boot id>", so a panel can find it.
//
// All the network work runs in its own task on the other core: a slow or dead link can never
// hold up the servo loop. Lines that don't fit while the link is slow are dropped whole.
//
// Flashing over WiFi: "ota arm" (main.cpp) lets one firmware in on TCP port 3335 for the next 60 s,
// with a one-time token the board prints only to the panel's link (@ota <port> <token> <env>). The
// panel connects, sends "biped-ota <token> <size> <md5>" and the image; the board writes it to the
// other app slot, checks the MD5 and restarts into it. Anything wrong (a bad token, a stall, a short
// or corrupt image) and the board keeps running the firmware it has. The PC only connects out, so
// its firewall never asks.
#pragma once
#include <Print.h>

namespace wifiLink {

void begin();                       // loads the network from flash and starts joining it
bool command(const char *line);     // wifi | wifi set <hex name> <hex password> | wifi forget
bool nextLine(char *buf, size_t n); // a command line that came in over WiFi, if there is one
void uiState();                     // @wifi state ip rssi client name_hex
void update();                      // call every loop: says @wifi when anything changed
bool clientOn();                    // the panel is connected over WiFi now
bool up();                          // joined the network
uint16_t armOta(uint32_t &token);   // lets one flash in for 60 s: its port, or 0 when WiFi isn't up
bool otaBusy();                     // a firmware is coming in right now

}  // namespace wifiLink
