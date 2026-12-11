// The command line over WiFi: see wifi_link.h.
#include "wifi_link.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <freertos/ringbuf.h>
#include <string.h>

#include "suite.h"

namespace {

const uint16_t TCP_PORT = 3333, FIND_PORT = 3334, OTA_PORT = 3335;
const uint32_t JOIN_GIVE_UP_MS = 20000;   // after this it says it can't join (and keeps trying)
const uint32_t OTA_ARMED_MS = 60000;      // "ota arm" opens the door this long
const uint32_t OTA_IDLE_MS = 10000;       // a flash that stops sending this long is abandoned

RingbufHandle_t txRing = nullptr;   // whole lines on their way to the WiFi client (bytes)
RingbufHandle_t rxRing = nullptr;   // command lines that came from it (one item each)
volatile bool clientUp = false;
volatile uint32_t dropped = 0;      // lines that didn't fit while the link was slow

// Everything the firmware says, a whole line at a time: to USB when its buffer has room, and to
// the WiFi client while there is one. A line that doesn't fit is dropped whole, never waited for:
// a USB cable plugged into a PC that isn't reading it must not slow the servos down either.
// Only the loop task writes here; the WiFi task only reads the ring.
class Tee : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *b, size_t n) override {
    for (size_t i = 0; i < n; i++) {
      if (b[i] == '\n') {
        if (!over) {
          line[len++] = '\n';
          if (Serial.availableForWrite() >= (int)len) Serial.write(line, len);
          if (clientUp && txRing && xRingbufferSend(txRing, line, len, 0) != pdTRUE) dropped++;
        }
        len = 0;
        over = false;
      } else if (len < sizeof line - 1) {
        line[len++] = b[i];
      } else {
        over = true;
      }
    }
    return n;
  }

 private:
  uint8_t line[600];
  size_t len = 0;
  bool over = false;
};
Tee tee;

// What the WiFi task works from and reports. The loop task writes the network, the WiFi task
// does everything else.
enum State : uint8_t { OFF, JOINING, UP, FAILED };
const char *STATE_WORD[] = {"off", "joining", "up", "failed"};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
char ssid[33] = "", pass[65] = "";      // guarded by mux
volatile bool rejoin = false;
volatile State state = OFF;
volatile uint32_t ipNow = 0;
volatile int8_t rssiNow = 0;
volatile uint32_t otaTokenNow = 0, otaUntil = 0;   // armed while the token isn't 0 and the time hasn't run out
volatile bool otaIn = false;

// ---- a firmware over WiFi (see wifi_link.h). Runs in the WiFi task; the servo loop keeps going.
// Nothing here may print to con (only the loop task writes there): it answers on the socket.
bool readLine(WiFiClient &c, char *buf, size_t n, uint32_t ms) {
  size_t k = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms && c.connected()) {
    int ch = c.read();
    if (ch < 0) {
      vTaskDelay(1);
      continue;
    }
    if (ch == '\n') {
      buf[k] = 0;
      return true;
    }
    if (k < n - 1) buf[k++] = (char)ch;
  }
  return false;
}

void otaAnswer(WiFiClient &c, const char *what) {
  c.print(what);
  c.print('\n');
  c.flush();
}

void otaReceive(WiFiClient &c) {
  static uint8_t buf[4096];
  char head[96], tok[12] = "", md5[40] = "";
  unsigned long size = 0;
  uint32_t want = otaTokenNow;
  otaTokenNow = 0;                     // one try per "ota arm"
  c.setNoDelay(true);
  if (!readLine(c, head, sizeof head, 5000) || sscanf(head, "biped-ota %10s %lu %39s", tok, &size, md5) != 3) {
    otaAnswer(c, "error: no header");
    return;
  }
  if (!want || strtoul(tok, nullptr, 16) != want) {
    otaAnswer(c, "error: wrong or used token (send ota arm again)");
    return;
  }
  if (strlen(md5) != 32 || !Update.begin(size, U_FLASH)) {
    otaAnswer(c, size ? "error: it doesn't fit the app slot" : "error: no size");
    return;
  }
  Update.setMD5(md5);
  otaIn = true;
  otaAnswer(c, "go");
  size_t got = 0;
  uint32_t last = millis();
  bool ok = true;
  while (got < size) {
    int a = c.available();
    if (a > 0) {
      int n = c.read(buf, min((size_t)a, min(sizeof buf, (size_t)(size - got))));
      if (n > 0) {
        if (Update.write(buf, n) != (size_t)n) {
          ok = false;
          break;
        }
        got += n;
        last = millis();
      }
    } else if (!c.connected() || millis() - last > OTA_IDLE_MS) {
      ok = false;
      break;
    } else {
      vTaskDelay(1);
    }
  }
  if (ok && Update.end()) {            // end() checks the MD5 and switches the boot slot
    otaAnswer(c, "ok: restarting into it");
    delay(300);
    c.stop();
    ESP.restart();
  }
  char why[96];
  snprintf(why, sizeof why, "error: %s after %u of %lu bytes; the old firmware keeps running",
           got < size ? "the image stopped coming" : Update.errorString(), (unsigned)got, size);
  if (Update.isRunning()) Update.abort();
  otaIn = false;
  otaAnswer(c, why);
}

void drain(RingbufHandle_t r, bool bytes) {
  size_t n;
  void *p;
  while ((p = bytes ? xRingbufferReceiveUpTo(r, &n, 0, 4096) : xRingbufferReceive(r, &n, 0)))
    vRingbufferReturnItem(r, p);
}

void task(void *) {
  WiFiServer server(TCP_PORT), otaServer(OTA_PORT);
  bool otaServing = false;
  WiFiUDP udp;
  WiFiClient client;
  bool serving = false;
  char rx[256];
  size_t rxLen = 0;
  bool rxOver = false;
  uint32_t joinedAt = 0, rssiAt = 0;
  WiFi.persistent(false);              // the network lives in our own "wifi" namespace, not the driver's

  for (;;) {
    if (rejoin) {
      rejoin = false;
      char s[33], p[65];
      portENTER_CRITICAL(&mux);
      memcpy(s, ssid, sizeof s);
      memcpy(p, pass, sizeof p);
      portEXIT_CRITICAL(&mux);
      clientUp = false;
      if (client) client.stop();
      if (serving) {
        server.end();
        udp.stop();
        serving = false;
      }
      if (otaServing) {
        otaServer.end();
        otaServing = false;
        otaTokenNow = 0;
      }
      ipNow = 0;
      if (s[0]) {
        if (WiFi.getMode() != WIFI_OFF) WiFi.disconnect(false);
        WiFi.setHostname("biped");
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);              // no power save: it keeps the delay down to a few ms
        WiFi.setAutoReconnect(true);
        WiFi.begin(s, p);
        WiFi.setTxPower(WIFI_POWER_11dBm); // less current per burst than full power, kinder to the 5 V
        state = JOINING;
        joinedAt = millis();
      } else {
        if (WiFi.getMode() != WIFI_OFF) WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        state = OFF;
      }
      memset(p, 0, sizeof p);
    }

    if (state != OFF) {
      bool up = WiFi.status() == WL_CONNECTED;
      if (up) {
        if (!serving) {
          server.begin();
          server.setNoDelay(true);
          udp.begin(FIND_PORT);
          serving = true;
        }
        state = UP;
        ipNow = (uint32_t)WiFi.localIP();
        if (millis() - rssiAt > 2000) {
          rssiAt = millis();
          rssiNow = WiFi.RSSI();
        }
      } else if (state == UP) {
        state = JOINING;               // lost the network: it reconnects by itself
        joinedAt = millis();
        ipNow = 0;
      } else if (state == JOINING && millis() - joinedAt > JOIN_GIVE_UP_MS) {
        state = FAILED;
      }
    }

    if (serving) {
      if (server.hasClient()) {        // a new panel replaces the old one
        WiFiClient c = server.available();
        clientUp = false;
        if (client) client.stop();
        client = c;
        client.setNoDelay(true);
        rxLen = 0;
        rxOver = false;
        drain(txRing, true);
        clientUp = true;
      }
      if (clientUp && !client.connected()) {
        clientUp = false;
        client.stop();
      }
      while (clientUp && client.available() > 0) {
        int ch = client.read();
        if (ch < 0) break;
        if (ch == '\n' || ch == '\r') {
          if (rxLen && !rxOver) {
            rx[rxLen] = 0;
            xRingbufferSend(rxRing, rx, rxLen + 1, 0);
          }
          rxLen = 0;
          rxOver = false;
        } else if (rxLen < sizeof rx - 1) {
          rx[rxLen++] = (char)ch;
        } else {
          rxOver = true;
        }
      }
      if (clientUp) {
        size_t n;
        uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(txRing, &n, 0, 1460);
        if (p) {
          client.write(p, n);
          vRingbufferReturnItem(txRing, p);
        }
      }
      int size = udp.parsePacket();
      if (size > 0) {
        char q[16];
        int k = udp.read(q, sizeof q - 1);
        q[k > 0 ? k : 0] = 0;
        if (!strncmp(q, "biped?", 6)) {
          udp.beginPacket(udp.remoteIP(), udp.remotePort());
          udp.printf("biped_suite %s %08lx\n", WiFi.localIP().toString().c_str(), (unsigned long)g_bootId);
          udp.endPacket();
        }
      }
    }
    // the door for a firmware: open only while armed
    bool armed = serving && otaTokenNow && (int32_t)(otaUntil - millis()) > 0;
    if (armed && !otaServing) {
      otaServer.begin();
      otaServing = true;
    } else if (!armed && otaServing) {
      otaServer.end();
      otaServing = false;
      otaTokenNow = 0;
    }
    if (otaServing && otaServer.hasClient()) {
      WiFiClient oc = otaServer.available();
      otaReceive(oc);                  // returns only when it failed: a good one restarts the board
      oc.stop();
    }
    vTaskDelay(pdMS_TO_TICKS(clientUp ? 1 : 5));
  }
}

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// "4142" -> "AB". False if it isn't whole bytes of hex or doesn't fit.
bool unhex(const char *h, char *out, size_t n) {
  size_t k = 0;
  if (!h) return false;
  if (!strcmp(h, "-")) {               // "-" is an empty string (an open network's password)
    out[0] = 0;
    return true;
  }
  for (; h[0] && h[1]; h += 2) {
    int a = hexNibble(h[0]), b = hexNibble(h[1]);
    if (a < 0 || b < 0 || k + 1 >= n) return false;
    out[k++] = (char)(a * 16 + b);
  }
  out[k] = 0;
  return !h[0];
}

void hexOut(const char *s) {
  if (!*s) con.print('-');
  for (; *s; s++) con.printf("%02x", (uint8_t)*s);
}

void say() {
  char s[33];
  portENTER_CRITICAL(&mux);
  memcpy(s, ssid, sizeof s);
  portEXIT_CRITICAL(&mux);
  switch (state) {
    case OFF:
      con.println("wifi: off, no network set. Set one over USB: wifi set, or the panel's Board page.");
      break;
    case JOINING:
      con.printf("wifi: joining \"%s\"...\n", s);
      break;
    case UP:
      con.printf("wifi: on \"%s\" at %s, signal %d dBm. The panel connects to TCP port %u.\n", s,
                 IPAddress(ipNow).toString().c_str(), rssiNow, TCP_PORT);
      break;
    case FAILED:
      con.printf("wifi: can't join \"%s\" (still trying). Is it 2.4 GHz, and the password right?\n", s);
      break;
  }
}

}  // namespace

Print &con = tee;

namespace wifiLink {

void begin() {
  txRing = xRingbufferCreate(16384, RINGBUF_TYPE_BYTEBUF);
  rxRing = xRingbufferCreate(2048, RINGBUF_TYPE_NOSPLIT);
  Preferences p;
  if (p.begin("wifi", true)) {
    p.getString("ssid", ssid, sizeof ssid);
    p.getString("pass", pass, sizeof pass);
    p.end();
  }
  xTaskCreatePinnedToCore(task, "wifi_link", 8192, nullptr, 1, nullptr, 0);   // core 0, with the WiFi stack
  if (ssid[0]) {
    rejoin = true;
    con.printf("wifi: joining \"%s\"...\n", ssid);
  }
}

bool command(const char *line) {
  if (strcmp(line, "wifi") && strncmp(line, "wifi ", 5)) return false;
  char copy[260];
  strncpy(copy, line, sizeof copy - 1);
  copy[sizeof copy - 1] = 0;
  char *save_ = nullptr;
  strtok_r(copy, " \t", &save_);
  char *what = strtok_r(nullptr, " \t", &save_);
  char *a = strtok_r(nullptr, " \t", &save_);
  char *b = strtok_r(nullptr, " \t", &save_);

  if (!what) {
    say();
    if (dropped) con.printf("wifi: %lu lines dropped while the link was slow\n", (unsigned long)dropped);
  } else if (!strcmp(what, "set")) {
    // wifi set <name in hex> <password in hex, or - for none>: hex, so spaces and any character
    // get through. The password is never printed, not even back to the panel.
    char s[33], p[65];
    if (!unhex(a, s, sizeof s) || !unhex(b, p, sizeof p) || !s[0] || (p[0] && strlen(p) < 8)) {
      con.println("usage: wifi set <network name in hex> <password in hex, or ->   (hex so spaces and symbols get through; the panel's Set up WiFi does this for you)");
      memset(p, 0, sizeof p);
      return true;
    }
    Preferences pr;
    bool ok = pr.begin("wifi", false) && pr.putString("ssid", s) && (pr.putString("pass", p) || !p[0]);
    pr.end();
    portENTER_CRITICAL(&mux);
    memcpy(ssid, s, sizeof ssid);
    memcpy(pass, p, sizeof pass);
    portEXIT_CRITICAL(&mux);
    memset(p, 0, sizeof p);
    rejoin = true;
    con.printf("wifi: network \"%s\" %s, joining it\n", s, ok ? "kept in flash" : "NOT SAVED in flash (this run only)");
  } else if (!strcmp(what, "forget")) {
    Preferences pr;
    if (pr.begin("wifi", false)) {
      pr.clear();
      pr.end();
    }
    portENTER_CRITICAL(&mux);
    memset(ssid, 0, sizeof ssid);
    memset(pass, 0, sizeof pass);
    portEXIT_CRITICAL(&mux);
    rejoin = true;
    con.println("wifi: network forgotten, WiFi off");
  } else {
    con.println("usage: wifi | wifi set <name hex> <password hex> | wifi forget");
  }
  if (g_ui) uiState();
  return true;
}

bool nextLine(char *buf, size_t n) {
  if (!rxRing) return false;
  size_t size;
  char *p = (char *)xRingbufferReceive(rxRing, &size, 0);
  if (!p) return false;
  strncpy(buf, p, n - 1);
  buf[n - 1] = 0;
  vRingbufferReturnItem(rxRing, p);
  return true;
}

void uiState() {
  char s[33];
  portENTER_CRITICAL(&mux);
  memcpy(s, ssid, sizeof s);
  portEXIT_CRITICAL(&mux);
  con.printf("@wifi %s %s %d %d ", STATE_WORD[state], ipNow ? IPAddress(ipNow).toString().c_str() : "-",
             state == UP ? rssiNow : 0, clientUp);
  hexOut(s);
  con.println();
}

void update() {
  static State lastState = OFF;
  static uint32_t lastIp = 0;
  static bool lastClient = false;
  static uint32_t checked = 0;
  if (millis() - checked < 100) return;
  checked = millis();
  State st = state;
  uint32_t ip = ipNow;
  bool cl = clientUp;
  if (st == lastState && ip == lastIp && cl == lastClient) return;
  bool news = st != lastState || ip != lastIp;
  lastState = st;
  lastIp = ip;
  lastClient = cl;
  if (news && st != OFF) say();
  if (g_ui) uiState();
}

bool clientOn() { return clientUp; }

bool up() { return state == UP; }

uint16_t armOta(uint32_t &token) {
  if (state != UP) return 0;
  do token = esp_random(); while (!token);
  otaUntil = millis() + OTA_ARMED_MS;
  otaTokenNow = token;
  return OTA_PORT;
}

bool otaBusy() { return otaIn; }

}  // namespace wifiLink
