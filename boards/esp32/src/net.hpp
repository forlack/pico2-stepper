#pragma once
// The ESP32's I/O channels on core 0, so core 1 only handles motion, planning and stepping:
//   USB serial (UART0, 115200) and WiFi WebSocket at ws://<board>/ws (Motion Protocol v1:
//   JSON control/telemetry + C1 Binary Cartesian frames).
//
// WiFi credentials live in NVS on the board, set with `wifi ssid <NAME>` and
// `wifi password <PASS>` over any channel (`host/wifi_setup.py` sends them from
// ~/.config/motion/wifi). The board joins at once, and rejoins automatically after dropouts.
#include <cstddef>

namespace net {
void start();                                          // app_main, before the motion task
size_t read(char* out, size_t max);                    // core 1 only: what has arrived, 0 if none
void write(const char* text, size_t length);           // any task: to every channel
bool wifi_cmd(const char* args, char* out, size_t sz); // JSON WiFi command/status
}  // namespace net
