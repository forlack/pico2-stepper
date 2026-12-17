#pragma once
// Runs G-code on the board: lines in, joined moves out, with pauses. Plain C++, used by the
// Pico and the ESP32 firmware and tested on the PC (tests/gcode_runner_test.cpp).
//
//   g LINE -> gcode::Parser (with the machine's kinematics) -> move queue -> poll()
//          -> JoinedOutput (the board's joined-move planner)
//
// A G4 pause ends the joined moves, waits for the motors to stop, then waits its time. A pen
// change does the same, then moves the pen (JoinedOutput::pen) and waits for it.
// The sender sends a line only while there's room, as with a Grbl sender's "ok".
// The machine's kinematics (a wall plotter) come from its config.
//
// Two ways to run:
//   program (gcode begin ... gcode end): ends after its last move, or at M2.
//   stream (Grbl, core/control/grbl.cpp): never ends. The modes (G90/G91, F, G92) carry on
//   from line to line, M2 resets them, and the joined moves end on their own once the
//   planner is at rest with nothing queued. A stream can hold (feed hold): the caller stops
//   the motors, and resume() carries on exactly where they stopped, from a history of the
//   moves sent (MoveHistory) and the steps made. It can also jog ($J=), and drop what's
//   queued (Stop, jog cancel) and carry on from wherever the motors stopped.
#include <cstdint>

#include "gcode.hpp"
#include "machine.hpp"
#include "wall_plotter.hpp"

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
    // Lifts or lowers the pen; the motors have stopped. Sets how long to wait for it.
    virtual const char* pen(bool down, double& wait_seconds) {
        (void)down, (void)wait_seconds;
        return "this board has no pen";
    }
    virtual bool pen_down() { return false; }  // where the pen is now
    // Joined moves are open, but every move given has been made and the motors are at rest.
    virtual bool resting() { return false; }
    // Steps made on each axis since begin(), counting both directions. For a feed hold.
    virtual void steps_made(uint64_t counts[2]) { counts[0] = counts[1] = 0; }
    // Called about every kFeedUs while a line's moves are queued: plan and refill the
    // motors' steps. A long wall-plotter line is many segments, and on the ESP32 they take
    // longer than the steps the motors have ready.
    virtual void keep_fed() {}
};

// The moves sent to the planner since its last begin(), so a feed hold can send again the ones
// a stop threw away. Big enough for every move the planner can hold (256 waiting and 256
// planned on the ESP32). The caller owns it: a board without feed hold needn't spend the RAM.
struct MoveHistory {
    static constexpr uint32_t kSize = 512;  // power of two
    gcode::Move moves[kSize];
};

// Motion Protocol v1 — C1 Binary Cartesian record (16 bytes, little-endian).
struct BinCartesianOp {
    uint8_t op;     // 1: MoveAbs (G1), 2: RapidAbs (G0), 3: Pen (x!=0 down),
                    // 4: Pause (x seconds), 5: SetOrigin (G92 x,y), 6: End
    uint8_t flags;  // bit 0: has_feed
    uint16_t pad;
    float x;
    float y;
    float feed;     // mm/min when flags & 1
};
static_assert(sizeof(BinCartesianOp) == 16, "BinCartesianOp must be 16 bytes");

class GcodeRunner : gcode::Output {
public:
    static constexpr uint32_t kQueue = 512;     // moves and pauses, power of two
    static constexpr uint32_t kFeedUs = 1000;   // JoinedOutput::keep_fed() while parsing
    static constexpr uint32_t kLineRoom = 128;  // a line is taken only with this much room
    // A line is cut into at most this many pieces, plus a pen change: it always fits.
    static constexpr int kMaxSegments = kLineRoom - 2;

    enum class State { Idle, Running, Done, Failed };

    // A program or a stream, on `m` (which must have its motion numbers). Not while moving.
    // kinematics: nullptr for the config's own (Cartesian, or its wall plotter).
    const char* begin(const Machine& m, const gcode::Limits& limits, JoinedOutput& out,
                      bool x_only = false, const gcode::Kinematics* kinematics = nullptr,
                      bool stream = false);
    // One line: nullptr, "busy" (no room yet: send it again later), or the parser's error.
    const char* line(const char* text);
    // Motion Protocol v1 C1 binary op: same "busy" / error contract as line().
    const char* binary_cartesian(const BinCartesianOp& op);
    void end();     // program: no more lines, run out what's queued
    void cancel();  // program: drop what's queued. The caller stops the planner itself
    void reset();   // forget everything, without reporting an end. The caller stops the planner
    void poll();    // often, from the main loop

    // ---- Streams ----
    void set_history(MoveHistory* history) { history_ = history; }
    // Feed hold: stop sending moves. True if the caller must stop the motors (they're running
    // joined moves). Lines are still taken while held.
    bool hold();
    void resume();       // after hold(): carry on once the motors have stopped
    // Drop everything queued (Stop, jog cancel). The caller stops the motors; the stream
    // carries on from where they stop.
    void cancel_moves();
    // The motors stopped by themselves (an underrun): end the program with this error, as a
    // failure of its own would.
    void stop_with(const char* error) {
        if (active()) fail(error);
    }
    // $J=: one jog line (G90/G91, X/Y, F), run as G1 without changing the stream's modes.
    // Only when idle(). nullptr, or why not.
    const char* jog(const char* text);

    State state() const { return state_; }
    bool active() const { return state_ == State::Running; }
    bool streaming() const { return active() && stream_; }
    bool held() const { return held_; }
    bool jogging() const { return jogging_; }
    // Nothing queued, sent, held or waiting: the machine is idle (once the motors stop).
    bool idle() const;
    uint32_t room() const { return kQueue - (tail_ - head_); }
    uint32_t lines() const { return lines_; }
    uint32_t pushed() const { return pushed_; }  // moves, pauses and pen changes queued, ever
    // FNV-1a of every move queued since the last call: its steps (int32 each) and its speed's
    // bits, and of the steps alone. $Perf prints them, so a test can compare the board's moves
    // with gcode.py's to the bit.
    void take_fingerprints(uint64_t& moves, uint64_t& steps);
    const char* error() const { return error_; }  // after Failed
    bool take_finished();  // true once when a program ends (Done or Failed)
    const gcode::Parser* parser() const { return parser_; }  // while running: modes, offsets

private:
    enum class Kind : uint8_t { Move, Pause, Pen };
    struct Item {
        Kind kind;
        bool down;       // Pen
        double seconds;  // Pause
        gcode::Move move;
    };
    void move(const gcode::Move& m) override;
    void pause(double seconds) override;
    void pen(bool down) override;
    bool stop_here(const Item& item) const { return item.kind != Kind::Move; }
    void push(const Item& item);
    void fail(const char* error);
    void restart_parser();  // fresh modes, at the planned position (M2 in a stream)
    // History: [h_head_, h_sent_) went to the planner since its begin(); [h_sent_, h_tail_)
    // are to be sent again after a hold. h_base_* is where the first entry starts.
    bool replaying() const { return history_ && h_sent_ != h_tail_; }
    void history_begin();
    void record(const gcode::Move& m);
    bool find_rest();  // after a hold stopped the motors: what's left to send again

    JoinedOutput* out_ = nullptr;
    gcode::Parser* parser_ = nullptr;
    alignas(gcode::Parser) unsigned char parser_space_[sizeof(gcode::Parser)];
    gcode::Settings settings_;
    Item items_[kQueue];
    uint32_t head_ = 0, tail_ = 0;
    double accel_ = 0, corner_ = 0, weight_ = 1;
    State state_ = State::Idle;
    bool stream_ = false;
    bool ending_ = false, joined_ = false, overflow_ = false, finished_ = false;
    bool held_ = false, resume_ = false, stopping_ = false, reposition_ = false, jogging_ = false;
    gcode::WallPlotter wall_;
    bool waiting_ = false;       // a pause or pen: waiting for the motors, then the time
    uint64_t pause_until_ = 0;   // 0 while waiting for the motors
    uint64_t fed_us_ = 0;        // the last keep_fed()
    uint32_t pushed_ = 0;
    static constexpr uint64_t kFnvStart = 14695981039346656037ull;
    uint64_t fingerprint_ = kFnvStart, steps_fingerprint_ = kFnvStart;
    uint32_t lines_ = 0;
    const char* error_ = nullptr;
    char jog_error_[128] = {};
    MoveHistory* history_ = nullptr;
    uint32_t h_head_ = 0, h_sent_ = 0, h_tail_ = 0;
    int64_t h_base_position_[2] = {0, 0};
    uint64_t h_base_steps_[2] = {0, 0};
};
