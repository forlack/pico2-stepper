#pragma once
// Runs G-code on the board: lines in, joined moves out, with pauses. Plain C++, used by the
// Pico and the ESP32 firmware and tested on the PC (tests/gcode_runner_test.cpp).
//
//   g LINE -> gcode::Parser (with the machine's kinematics) -> move queue -> poll()
//          -> JoinedOutput (the board's joined-move planner)
//
// A G4 pause ends the joined moves, waits for the motors to stop, then waits its time.
// The sender sends a line only while there's room, as with a Grbl sender's "ok".
#include <cstdint>

#include "gcode.hpp"
#include "machine.hpp"

// What the board's joined-move planner offers. Moves are in the machine's directions.
class JoinedOutput {
public:
    virtual ~JoinedOutput() = default;
    // accel and corner: along the path in X microsteps. y_weight: X microsteps per Y one.
    virtual const char* begin(double accel, double corner, double y_weight) = 0;
    virtual const char* add(const gcode::Move* moves, uint32_t count) = 0;  // all or none
    virtual const char* end() = 0;
    virtual uint32_t free_moves() = 0;
    virtual uint32_t max_batch() = 0;     // most moves in one add()
    virtual bool moving() = 0;            // the joined moves haven't finished
    virtual int64_t position(int axis) = 0;
    virtual uint64_t now_us() = 0;
};

class GcodeRunner : gcode::Output {
public:
    static constexpr uint32_t kQueue = 512;     // moves and pauses, power of two
    static constexpr uint32_t kLineRoom = 128;  // a line is taken only with this much room

    enum class State { Idle, Running, Done, Failed };

    // A program, on `m` (which must have its motion numbers). Not while moving.
    const char* begin(const Machine& m, const gcode::Limits& limits, JoinedOutput& out,
                      bool x_only = false, const gcode::Kinematics* kinematics = nullptr);
    // One line: nullptr, "busy" (no room yet: send it again later), or the parser's error.
    const char* line(const char* text);
    void end();     // no more lines: run out what's queued
    void cancel();  // drop what's queued. The caller stops the planner itself
    void poll();    // often, from the main loop

    State state() const { return state_; }
    bool active() const { return state_ == State::Running; }
    uint32_t room() const { return kQueue - (tail_ - head_); }
    uint32_t lines() const { return lines_; }
    const char* error() const { return error_; }  // after Failed
    bool take_finished();  // true once when a program ends (Done or Failed)

private:
    struct Item {
        bool pause;
        double seconds;
        gcode::Move move;
    };
    void move(const gcode::Move& m) override;
    void pause(double seconds) override;
    void push(const Item& item);
    void fail(const char* error);

    JoinedOutput* out_ = nullptr;
    gcode::Parser* parser_ = nullptr;
    alignas(gcode::Parser) unsigned char parser_space_[sizeof(gcode::Parser)];
    Item items_[kQueue];
    uint32_t head_ = 0, tail_ = 0;
    double accel_ = 0, corner_ = 0, weight_ = 1;
    State state_ = State::Idle;
    bool ending_ = false, joined_ = false, overflow_ = false, finished_ = false;
    bool waiting_ = false;       // a pause: waiting for the motors, then the time
    uint64_t pause_until_ = 0;   // 0 while waiting for the motors
    uint32_t lines_ = 0;
    const char* error_ = nullptr;
};
