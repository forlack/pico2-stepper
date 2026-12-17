#pragma once
// Grbl 1.1 streaming, so G-code senders work with this board as with Grbl or FluidNC: lines
// in, `ok` or `error:N` out, `?` for a status report, `!` hold, `~` resume, Ctrl-X reset,
// `$` commands and `$J=` jogs. The Controller speaks it (core/control/grbl.cpp) alongside
// its own JSON protocol for the dashboard; these are the plain parts, tested on the PC.
//
// Which protocol: the board starts in Grbl and prints the banner. A line starting with a
// JSON command word (status, axes, g, ...) or `#` (the dashboard's first line) switches to
// JSON. In JSON, Ctrl-X, a `?`, `!` or `~` at the start of a line, or a line that isn't a
// JSON command (G-code, `$`) switches back.
namespace grbl {
constexpr const char* kBanner = "Grbl 1.1h ['$' for help]";
constexpr unsigned char kReset = 0x18, kJogCancel = 0x85;

// Grbl's error number for one of the parser's or runner's messages.
int error_code(const char* message);
// True if the line is for the JSON protocol: its first word is a JSON command, or it
// starts with #.
bool json_command(const char* line);
// True for Grbl's realtime characters, taken from the stream wherever they are.
inline bool realtime(unsigned char c) { return c == '?' || c == '!' || c == '~' || c == kReset || c >= 0x80; }
}  // namespace grbl
