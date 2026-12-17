// Checks the saved config record and upload (src/saved_config.cpp) on the PC.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "saved_config.hpp"

namespace {
int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL %s\n", what);
        ++failures;
    }
}

std::string escaped;
void put(char c) { escaped += c; }
}  // namespace

int main() {
    using namespace saved_config;
    std::vector<uint8_t> record(kRecordSize, 0xFF);
    Saved saved;
    check(!decode(record.data(), saved), "erased flash has nothing saved");

    // Upload lines, then save them.
    Upload upload;
    check(upload.add_line("x") != nullptr, "a line before begin is refused");
    upload.begin();
    const char* lines[] = {"# X: a ULN2003", "", "[stepper_x]", "driver: uln2003",
                           "pins: gpio6, gpio7, gpio8, gpio9   # \"IN1\"\tto IN4"};
    for (const char* line : lines) check(!upload.add_line(line), "lines are taken");
    const std::string text = "# X: a ULN2003\n\n[stepper_x]\ndriver: uln2003\n"
                             "pins: gpio6, gpio7, gpio8, gpio9   # \"IN1\"\tto IN4\n";
    check(upload.text() == text && upload.length() == text.size(), "the text is the lines");
    check(!encode("x uln2003 6 half", upload.text(), upload.length(), record.data()), "encode");
    check(decode(record.data(), saved), "decode");
    check(!strcmp(saved.axes, "x uln2003 6 half"), "the axes words come back");
    check(saved.text == text && saved.text_length == text.size(), "the text comes back");

    // Damage is noticed.
    std::vector<uint8_t> bad = record;
    bad[40] ^= 1;
    check(!decode(bad.data(), saved), "a changed byte is noticed");
    bad = record;
    bad[0] = 0;
    check(!decode(bad.data(), saved), "a wrong magic number is noticed");

    // Limits.
    check(encode("", "", 0, record.data()) != nullptr, "axes words are needed");
    const std::string longest(kMaxText, 'a');
    check(!encode("x a4988 3 4 !2", longest.data(), longest.size(), record.data()), "longest text fits");
    check(decode(record.data(), saved) && saved.text_length == kMaxText, "longest text comes back");
    check(encode("x a4988 3 4 !2", longest.data(), longest.size() + 1, record.data()) != nullptr,
          "longer text is refused");
    const std::string line(kMaxLine, 'b'), long_line(kMaxLine + 1, 'b');
    upload.begin();
    check(!upload.add_line(line.c_str()), "the longest line is taken");
    check(upload.add_line(long_line.c_str()) != nullptr && !upload.started(),
          "a longer line is refused and ends the upload");
    upload.begin();
    const char* error = nullptr;
    for (int i = 0; i < 100 && !error; ++i) error = upload.add_line(line.c_str());
    check(error && !strcmp(error, "config too long") && !upload.started(), "too much text is refused");

    // JSON escaping.
    const char raw[] = "a\"b\\c\nd\te\x01 \xc2\xb5";
    json_escape(raw, sizeof raw - 1, put);
    check(escaped == "a\\\"b\\\\c\\nd\\te\\u0001 \xc2\xb5", "JSON escaping");

    if (failures) return 1;
    printf("saved config tests passed\n");
    return 0;
}
