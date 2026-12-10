// Which ESP32 the robot is built on, and its pins there. The PlatformIO environment picks it:
//   suite   the ESP32-S3 N16R8 (Freenove-style S3 CAM board), on its own USB port
//   wrover  the Freenove ESP32-WROVER-DEV (ESP32-WROVER-B), through its CH340 USB chip
// Everything else in the firmware is the same on both. A PC-side tool reads the pins from the board
// (@joint, @wires lines), so nothing on the PC side has to know which one it is.
#pragma once

#include <sdkconfig.h>
#include <stdint.h>

namespace board {

#if CONFIG_IDF_TARGET_ESP32S3
// The S3 pin map. The S3's camera socket uses all eight of these, so no camera with the servos on.
constexpr const char *NAME = "esp32-s3";
constexpr const char *ENV = "suite";        // the PlatformIO environment that builds for it (used when flashing over WiFi)
constexpr uint8_t LH = 4, LK = 5, LA = 6, RH = 7, RK = 15, RA = 16;
constexpr uint8_t SDA = 8, SCL = 9;
constexpr uint32_t BAUD = 115200;   // its own USB port: the number makes no difference

#elif CONFIG_IDF_TARGET_ESP32
// The ESP32-WROVER-B pin map (tried 2026-12-07). The S3's numbers can't move across: GPIO 6 to 11 are the module's
// flash and 16/17 its PSRAM, and 0, 2, 5, 12, 14, 15 are strapping pins or toggle while the chip
// boots (a servo there would kick at every power-up). 32 33 25 26 27 are neighbours on the left
// header and 13 is three below them; 21 and 22 are the usual I2C pins, on the right header.
// 25, 26, 27, 21 and 22 also go to the board's camera socket: keep its ribbon out.
constexpr const char *NAME = "esp32-wrover";
constexpr const char *ENV = "wrover";
constexpr uint8_t LH = 32, LK = 33, LA = 25, RH = 26, RK = 27, RA = 13;
constexpr uint8_t SDA = 21, SCL = 22;
constexpr uint32_t BAUD = 460800;   // through the CH340: 115200 is too slow for @live at 25 Hz plus the
                                    // state dumps. The desktop panel opens every port at this speed.

#else
#error "Build the suite (ESP32-S3) or wrover (ESP32-WROVER-B) environment: no pin map for this chip"
#endif

}  // namespace board
