// Biped firmware: the six SG90s and the MPU-6050 of the SG90 biped, on the ESP32-S3 or the
// ESP32-WROVER-B (board.h has the pins of each; the PlatformIO environment picks the board).
//
// It replaces the earlier single-leg tester, IMU test and setup sketches: everything they did is in
// here, for both legs at once. A desktop panel (the "Biped Suite", not part of this repository) can
// drive it over USB or WiFi using the "@" lines below, but a plain serial monitor is enough.
// Every servo stays limp at power-up; the MPU measures its gyro for 2 s first, so let the robot
// sit still when switching on.
//
// Serial monitor at 115200 on the S3, 460800 on the WROVER-B:
//
//   c | c l | c r          centre all six, or one leg (powers them up one at a time)
//   lh 20                  one joint to an angle      (lh lk la rh rk ra)
//   pose 0 0 0 0 0 0       all six at once, in that order
//   lean 12                roll both ankles so the body leans over the left foot (- = right)
//   test | test l | test lh   direction test: each joint +, back, -, back, one at a time
//   leg l | leg r          a slow step in the air with one leg (hold the robot up)
//   sweep 30 | sweep l 30  sweep joints together, degrees each way
//   walk 6 | walk 6 12 20 150   the shuffle: steps, lean, swing (degrees), hold (ms)
//   rock 10 | rock 10 30 9 1.3 0   rock and step: steps, swing, tilt (degrees), rocks a second, lift
//   heading on | heading off   the gyro steers every walk to keep its heading (on at power-up)
//   heading reset         forget the steer the last walks learned (each walk starts from the last one's;
//                         it's kept in flash, so a restart doesn't forget it)
//   heading rocksign -1   the rock steers the other way round (1 is the default; until a restart)
//   heading fixed 1 hips  a test: every walk steers a fixed amount through both|ankles|hips|time, no
//                         hold; heading on (or off) ends it
//   heading still 10      stand still that many seconds and report how far the gyro's heading crept
//   ota arm               let one firmware in over WiFi for 60 s (the desktop panel's Flash button does it all)
//   trim lh -30           shift a joint's centre, microseconds
//   zero | zero l | zero lh   where the joints are now becomes their 0 (into the trims, nothing moves)
//   gain lh 10.5           microseconds per degree (SG90s are about 10)
//   flip lh | ok lh | unok lh   reverse a joint / its direction is right: full range / not sure
//   save | forget          keep the servo calibration in flash / back to the defaults
//   bench on | bench off   loose servos only: limits +/-60, guards off
//   speed 60               degrees per second, 10 to 120
//   s                      stop and hold where they are
//   x                      cut the signal to all six (limp)
//   show | check           angles, trims, pulses / measure the pulses on the pins
//   imu | imu on | imu off the lean once / 10 times a second
//   cal | cal save         gyro calibration (still for 2 s) / keep its offsets in flash
//   acal | acal clear | stop   six-side accelerometer calibration
//   avg                    one second of the accelerometer, averaged
//   mount set <9> | mount clear   how the MPU board sits in the robot (rows forward, left, up)
//   wifi | wifi forget     the WiFi link's state / forget the network (wifi set takes hex strings, see the README)
//
// Joint angles: hip + swings the thigh forward, knee + folds the shin back, ankle + rolls the
// sole outward. On a planted leg keep knee == hip so the shin stays upright and the foot flat.
//
// For the desktop panel: "ui on" adds "@" lines (state after every change, and @live 25 times a second:
// ms busy onbits angle x6 target x6 raw x3 accel x3 gyro x3 pitch roll imu_ok). The panel says
// "ping" twice a second; after 5 s without a word from it the @ lines stop on their own, and a
// walk it started stops after 2 s (the robot goes back to standing): a walk never runs on blind.
//
// The same lines work over WiFi (wifi_link.h): TCP port 3333 on the board's address, so the
// robot can walk with no USB cable on it. Commands from USB and WiFi both land in handle().

#include <Arduino.h>
#include <string.h>

#include "board.h"
#include "imu.h"
#include "servos.h"
#include "suite.h"
#include "walk.h"
#include "wifi_link.h"

bool g_ui = false;

static uint32_t livePeriodMs = 40;   // 25 Hz
static uint32_t lastHeardMs = 0;
uint32_t g_bootId = 0;

static bool brownout = false;
static const uint32_t UI_SILENT_MS = 5000;
static const uint32_t WALK_SILENT_MS = 2000;   // a walk the panel started stops when it goes quiet this long

static void help() {
  con.println();
  con.printf("BIPED SUITE   %s   left hip %d knee %d ankle %d   right hip %d knee %d ankle %d   MPU SDA %d SCL %d\n",
             board::NAME, board::LH, board::LK, board::LA, board::RH, board::RK, board::RA, board::SDA, board::SCL);
  con.println("  c | c l | lh 20 | pose 0 0 0 0 0 0 | lean 12 | test lh | leg l | sweep l 30");
  con.println("  walk 6 | walk 6 12 20 150 | rock 10 | rock 10 30 9 1.3 0 | heading on | heading off | heading reset");
  con.println("  heading fixed 1 [both|ankles|hips|time] | heading fixed off   a steering test, no hold");
  con.println("  heading still 10   stand still and report how far the gyro's heading creeps");
  con.println("  ota arm   a desktop panel flashes a firmware over WiFi");
  con.println("  trim lh -30 | zero lh | gain lh 10 | flip lh | ok lh | save | forget | bench on | speed 60");
  con.println("  s = stop and hold | x = all limp | show | check | imu on | cal | acal | avg | wifi | help");
}

static void uiState() {
  servos::uiState();
  imu::uiState();
  walk::uiState();
  wifiLink::uiState();
  con.printf("@boot %d %lu %08lx\n", brownout, (unsigned long)millis(), (unsigned long)g_bootId);
  con.println("@stateend");
}

static void live() {
  uint8_t onBits = 0;
  for (int i = 0; i < servos::N; i++)
    if (servos::on(i)) onBits |= 1 << i;
  con.printf("@live %lu %d %d", (unsigned long)millis(), servos::busy(), onBits);
  for (int i = 0; i < servos::N; i++) con.printf(" %.2f", servos::angle(i));
  for (int i = 0; i < servos::N; i++) con.printf(" %.2f", servos::target(i));
  con.print(' ');
  imu::uiLive(con);
  con.println();
}

static bool number(const char *s, float &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  out = strtof(s, &end);
  return *end == 0 && isfinite(out);
}

static void handle(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  for (int n = strlen(line); n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t'); n--) line[n - 1] = 0;
  if (!*line) return;
  float v;

  if (!strcmp(line, "ping")) {
    if (g_ui) con.println("@pong");
  } else if (!strcmp(line, "ui on")) {
    g_ui = true;
    con.printf("@hello biped_suite 1 %s\n", board::NAME);
    uiState();
  } else if (!strcmp(line, "ui off")) {
    g_ui = false;
    con.println("panel gone: no more @ lines");
  } else if (!strcmp(line, "state")) {
    uiState();
  } else if (!strncmp(line, "rate ", 5) && number(line + 5, v)) {
    livePeriodMs = 1000 / (uint32_t)constrain(v, 5.0f, 100.0f);
  } else if (!strcmp(line, "help") || !strcmp(line, "h") || !strcmp(line, "?")) {
    help();
  } else if (!strcmp(line, "show")) {
    servos::show();
    imu::print(con);
  } else if (!strncmp(line, "lean ", 5) && number(line + 5, v)) {
    char cmd[24];
    v = constrain(v, -25.0f, 25.0f);
    snprintf(cmd, sizeof cmd, "la %.1f", v);   // feet stay parallel: right = -left
    servos::command(cmd);
    snprintf(cmd, sizeof cmd, "ra %.1f", -v);
    servos::command(cmd);
  } else if (!strcmp(line, "ota arm")) {
    // flashing over WiFi (wifi_link.h): limp first, and never in the middle of a walk
    uint32_t token = 0;
    if (walk::active()) {
      con.println("ota: not while a walk or the gyro still test runs");
    } else {
      uint16_t port = wifiLink::armOta(token);
      if (!port) {
        con.println("ota: WiFi isn't up, so there's no way in: flash over USB");
      } else {
        char x[] = "x";
        servos::command(x);   // limp: the board restarts at the end, and a powered servo would kick
        con.printf("ota: all limp; a firmware may come in on port %u for 60 s, then the board restarts into it\n", port);
        if (g_ui) con.printf("@ota %u %08lx %s\n", port, (unsigned long)token, board::ENV);
      }
    }
  } else if (wifiLink::command(line)) {
  } else if (imu::command(line)) {
  } else {
    char copy[160];   // the commands below cut their copy into words
    strncpy(copy, line, sizeof copy - 1);
    copy[sizeof copy - 1] = 0;
    if (walk::command(copy)) return;
    strncpy(copy, line, sizeof copy - 1);
    if (!servos::command(copy)) con.printf("unknown command: %s   (type help)\n", line);
  }
}

static void readSerial() {
  static char line[256];   // "wifi set" with a long name and password in hex is about 200
  static size_t len = 0;
  static bool tooLong = false;
  while (Serial.available()) {
    char ch = Serial.read();
    lastHeardMs = millis();
    if (ch == '\n' || ch == '\r') {
      line[len] = 0;
      if (tooLong) con.println("line too long, ignored");
      else handle(line);
      len = 0;
      tooLong = false;
    } else if (len < sizeof(line) - 1) {
      line[len++] = ch;
    } else {
      tooLong = true;
    }
  }
}

static void readWifi() {
  char line[256];
  while (wifiLink::nextLine(line, sizeof line)) {
    lastHeardMs = millis();
    handle(line);
  }
}

void setup() {
  servos::begin();   // pins low: servos stay limp while the gyro is measured
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxBufferSize(4096);   // native USB: room for a whole state report, and never hold
  Serial.setTxTimeoutMs(20);      // up the servos for long when nothing is reading
#else
  Serial.setTxBufferSize(4096);   // the UART through a USB chip: without this the 128-byte FIFO is all
                                  // the room there is, and the tee would drop most of a state report
#endif
  Serial.begin(board::BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);   // give a monitor a moment to catch the boot lines
  brownout = esp_reset_reason() == ESP_RST_BROWNOUT;
  g_bootId = esp_random() ^ micros();
  if (brownout) con.println("WARNING: the last reset was a brownout. The ESP32's supply sagged: check the 5 V.");
  imu::begin(con);
  walk::init();
  help();
  wifiLink::begin();   // after the gyro has measured itself: the radio starting up is a current spike
  con.println("all servos limp. c centres them; a desktop panel says ui on.");
}

void loop() {
  readSerial();
  readWifi();
  imu::update();
  servos::update();
  walk::update();
  wifiLink::update();
  if (g_ui && walk::active() && millis() - lastHeardMs > WALK_SILENT_MS) {
    walk::stop("lost the panel");   // never walk on blind: back to standing
  }
  if (g_ui && millis() - lastHeardMs > UI_SILENT_MS) {
    g_ui = false;   // the panel went away without saying so: stop filling the port
  }
  static uint32_t lastLive = 0, lastImu = 0;
  if (g_ui && millis() - lastLive >= livePeriodMs) {
    lastLive = millis();
    live();
  }
  if (!g_ui && imu::streaming() && millis() - lastImu >= 100) {
    lastImu = millis();
    imu::print(con);
  }
}
