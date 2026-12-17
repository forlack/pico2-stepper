#pragma once
// The machine config saved on the Pico: the PC's config file as text, plus the `axes`
// words the PC made from it. The Pico applies the words when it starts, and gives the
// text back with `cfg`, so the config lives on the board. Plain C++, so the PC tests can
// check the record format.
//
// One record fills one 4 KB flash sector:
//   magic "SCFG", version, axes length, text length, CRC-32 of both, then the axes words
//   and the text, each followed by a 0 byte. Erased flash (all 0xFF) means none is saved.
#include <cstddef>
#include <cstdint>

namespace saved_config {
constexpr size_t kRecordSize = 4096;  // one flash sector
constexpr size_t kMaxAxes = 246;      // as machine::format writes them (kMaxFormatted - 1)
static_assert(16 + kMaxAxes + 1 + 3800 + 1 <= kRecordSize, "the words and text fit one record");
constexpr size_t kMaxText = 3800;
constexpr size_t kMaxLine = 240;      // `cfg + LINE` must fit in a 255 character command

uint32_t crc32(const uint8_t* data, size_t length);

// Fills out (kRecordSize bytes). nullptr on success, or an error.
const char* encode(const char* axes, const char* text, size_t text_length, uint8_t* out);

// Points into the record. False if none is saved or it is damaged.
struct Saved {
    const char* axes = nullptr;  // 0-terminated
    const char* text = nullptr;  // 0-terminated
    size_t text_length = 0;
};
bool decode(const uint8_t* record, Saved& out);

// Collects the text from `cfg begin` and `cfg + LINE`, one line at a time.
class Upload {
public:
    void begin();
    const char* add_line(const char* line);  // nullptr, or an error that ends the upload
    bool started() const { return started_; }
    const char* text() const { return text_; }
    size_t length() const { return length_; }
    void clear() { started_ = false; length_ = 0; text_[0] = 0; }

private:
    char text_[kMaxText + 1] = {};
    size_t length_ = 0;
    bool started_ = false;
};

// Writes text as the inside of a JSON string, one character at a time.
void json_escape(const char* text, size_t length, void (*put)(char));
}  // namespace saved_config
