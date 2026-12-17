#pragma once
// The ESP32's channels to senders, on core 0, so core 1 only plans and steps:
//   USB serial (UART0, 115200), WiFi with a WebSocket at ws://<board>/ws (for the web app)
//   and raw TCP on port 23 (for senders such as UGS and EggSpiralbot's FluidNC bridge).
// Every channel carries the same byte stream (Grbl, or the dashboard's JSON): input from all
// of them goes to the controller in arrival order, and its output goes to all of them. One
// sender at a time; others can watch.
//
// WiFi credentials live in NVS on the board, set with $Sta/SSID= and $Sta/Password= (as
// FluidNC names them) over any channel; host/wifi_setup.py sends them from
// ~/.config/motion/wifi. The board joins at once, and again after a dropout.
#include <cstddef>

namespace net {
void start();                                  // app_main, before the motion task
size_t read(char* out, size_t max);            // core 1 only: what has arrived, 0 if none
void write(const char* text, size_t length);   // any task: to every channel
bool dollar(const char* text, char* reply, size_t size, bool& error);  // $Sta/...
void info(char* out, size_t size);             // the WiFi line for $I
}  // namespace net
