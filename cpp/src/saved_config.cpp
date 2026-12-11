#include "saved_config.hpp"

#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace saved_config {
namespace {
constexpr uint32_t kMagic = 0x47464353;  // "SCFG" in memory
constexpr uint16_t kVersion = 1;

struct Header {
    uint32_t magic;
    uint16_t version;
    uint16_t axes_length;  // without its 0 byte
    uint32_t text_length;  // without its 0 byte
    uint32_t crc;          // of the axes and the text, with their 0 bytes
};
static_assert(sizeof(Header) == 16, "the record layout is fixed");
}  // namespace

uint32_t crc32(const uint8_t* data, size_t length) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

const char* encode(const char* axes, const char* text, size_t text_length, uint8_t* out) {
    const size_t axes_length = strlen(axes);
    if (axes_length == 0 || axes_length > kMaxAxes) return "axes words missing or too long";
    if (text_length > kMaxText) return "config too long";
    if (memchr(text, 0, text_length)) return "config has a 0 byte";
    memset(out, 0xFF, kRecordSize);
    uint8_t* body = out + sizeof(Header);
    memcpy(body, axes, axes_length + 1);
    memcpy(body + axes_length + 1, text, text_length);
    body[axes_length + 1 + text_length] = 0;
    const size_t body_length = axes_length + 1 + text_length + 1;
    const Header h{kMagic, kVersion, static_cast<uint16_t>(axes_length),
                   static_cast<uint32_t>(text_length), crc32(body, body_length)};
    memcpy(out, &h, sizeof h);
    return nullptr;
}

bool decode(const uint8_t* record, Saved& out) {
    Header h;
    memcpy(&h, record, sizeof h);
    if (h.magic != kMagic || h.version != kVersion || h.axes_length == 0 ||
        h.axes_length > kMaxAxes || h.text_length > kMaxText) {
        return false;
    }
    const uint8_t* body = record + sizeof(Header);
    const size_t body_length = h.axes_length + 1 + h.text_length + 1;
    if (body[h.axes_length] != 0 || body[body_length - 1] != 0) return false;
    if (crc32(body, body_length) != h.crc) return false;
    out.axes = reinterpret_cast<const char*>(body);
    out.text = reinterpret_cast<const char*>(body + h.axes_length + 1);
    out.text_length = h.text_length;
    return true;
}

void Upload::begin() {
    clear();
    started_ = true;
}

const char* Upload::add_line(const char* line) {
    if (!started_) return "send cfg begin first";
    const size_t n = strlen(line);
    // Any error ends the upload, so cfg save can never store part of the text.
    if (n > kMaxLine || length_ + n + 1 > kMaxText) {
        clear();
        return n > kMaxLine ? "config line too long" : "config too long";
    }
    memcpy(text_ + length_, line, n);
    length_ += n;
    text_[length_++] = '\n';
    text_[length_] = 0;
    return nullptr;
}

void json_escape(const char* text, size_t length, void (*put)(char)) {
    static const char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < length; ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c == '"' || c == '\\') {
            put('\\');
            put(static_cast<char>(c));
        } else if (c == '\n') {
            put('\\');
            put('n');
        } else if (c == '\t') {
            put('\\');
            put('t');
        } else if (c < 0x20 || c == 0x7F) {
            for (const char k : {'\\', 'u', '0', '0', hex[c >> 4], hex[c & 15]}) put(k);
        } else {
            put(static_cast<char>(c));  // UTF-8 bytes pass through
        }
    }
}
}  // namespace saved_config
