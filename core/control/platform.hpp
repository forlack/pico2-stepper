#pragma once
// What a board without PIO provides to the timer-driven core (core/control/timer_stepper.*,
// core/control/controller.*): pins, a hardware timer that calls back at a set time, a lock, the
// clock, a serial line and storage for the saved config. The ESP32 firmware (boards/esp32/) and
// the PC simulator (sim/) each implement it. Plain C++.
#include <cstddef>
#include <cstdint>

class Platform {
public:
    virtual ~Platform() = default;

    // ---- Time ----
    virtual uint64_t now_us() = 0;
    // The step timer runs at this many ticks per second (the planner's "cycles").
    virtual uint32_t timer_hz() const = 0;
    virtual uint64_t ticks() = 0;  // the step timer's count now
    // Call TimerStepper::on_timer() once the count reaches `tick`, from an interrupt.
    // A tick already past fires at once.
    virtual void arm(uint64_t tick) = 0;
    virtual void disarm() = 0;

    // ---- Pins (any context, including the timer interrupt) ----
    virtual void pin_output(int pin, bool level) = 0;  // make it an output at this level
    virtual void pin_write(int pin, bool level) = 0;
    // IN1-IN4 of a ULN2003 at once, from bit 0 (IN1) on pins[0].
    virtual void write_coils(const int pins[4], uint32_t pattern) = 0;
    // A STEP pulse: high for at least 2 us, then low.
    virtual void step_pulse(int pin) = 0;
    virtual void delay_us(uint32_t us) = 0;
    // Which pins an axis may use: the board calls machine::set_board() at startup.

    // ---- A hobby servo (a pen): 50 pulses a second, from the main loop ----
    // False if this board can't. Pulses of `us` microseconds from then on; 0 stops them.
    virtual bool servo_start(int pin) { (void)pin; return false; }
    virtual void servo_write(int pin, uint32_t us) { (void)pin, (void)us; }
    virtual void servo_stop(int pin) { (void)pin; }

    // ---- Locking: keeps the timer interrupt out ----
    virtual void lock() = 0;
    virtual void unlock() = 0;

    // ---- Saved config: one record of saved_config::kRecordSize bytes ----
    virtual bool load_record(uint8_t* out) = 0;  // false if none
    virtual bool save_record(const uint8_t* record) = 0;
    virtual bool erase_record() = 0;

    // ---- Serial ----
    virtual int read_char() = 0;  // -1 if nothing is waiting
    virtual void write(const char* text, size_t length) = 0;

    // ---- Board ----
    virtual const char* name() const = 0;  // "esp32", "sim"
    // A Grbl $ command for the board itself (the ESP32's $Sta/... WiFi settings). True if it
    // is one: then reply holds a message for the sender (or ""), and error says if it failed.
    virtual bool dollar(const char* text, char* reply, size_t size, bool& error) {
        (void)text, (void)reply, (void)size, (void)error;
        return false;
    }
    // A line for $I about the board (WiFi state), or "".
    virtual void info(char* out, size_t size) {
        if (size) out[0] = 0;
    }
};

class Locked {
public:
    explicit Locked(Platform& p) : p_(p) { p_.lock(); }
    ~Locked() { p_.unlock(); }
    Locked(const Locked&) = delete;
    Locked& operator=(const Locked&) = delete;

private:
    Platform& p_;
};
