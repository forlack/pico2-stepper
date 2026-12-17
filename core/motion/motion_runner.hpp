#pragma once
// Pure C1 Binary Cartesian motion runner (zero ASCII G-code parsing):
//
//   BinCartesianOp -> Kinematics (Cartesian or WallPlotter) -> move queue -> poll()
//                  -> JoinedOutput (the board's joined-move planner)
//
// Plain C++ with no heap, compiled for the ESP32 and PC simulator. Keeps exact float32
// per-piece kinematics math (matching web/lib/kinematics/kinematics.js and host/gcode.py)
// while maintaining double Cartesian positions so long runs never drift.
#include <cstdint>

#include "kinematics.hpp"
#include "machine.hpp"
#include "wall_plotter.hpp"

namespace motion {
using gcode::kMaxAxes;
using gcode::real;

struct Limits {  // the board's
    double max_speed = 40000;       // microsteps/s, one axis
    double max_path_speed = 60000;  // X/Y: weighted microsteps/s along the path
    int64_t max_steps = 16000000;   // in one move, one axis
    int64_t max_xy_steps = 8000000; // X/Y: in one move, each axis
};

struct Move {
    int32_t steps[kMaxAxes];
    real speed;   // microsteps/s along the path, X microsteps
    bool slowed;  // asked for more than the axes' max speeds
};

// Motion Protocol v1 — C1 Binary Cartesian record (16 bytes, little-endian).
struct BinCartesianOp {
    uint8_t op;     // 1: MoveAbs, 2: RapidAbs, 3: Pen (x!=0 down),
                    // 4: Pause (x seconds), 5: SetOrigin (x,y), 6: End
    uint8_t flags;  // bit 0: has_feed
    uint16_t pad;
    float x;
    float y;
    float feed;     // mm/min when flags & 1
};
static_assert(sizeof(BinCartesianOp) == 16, "BinCartesianOp must be 16 bytes");

// What the board's joined-move planner offers. Moves are in the machine's directions.
class JoinedOutput {
public:
    virtual ~JoinedOutput() = default;
    virtual const char* begin(double accel, double corner, double y_weight) = 0;
    virtual const char* add(const Move* moves, uint32_t count) = 0;  // all or none
    virtual const char* end() = 0;
    virtual uint32_t free_moves() = 0;
    virtual uint32_t max_batch() = 0;
    virtual bool moving() = 0;
    virtual int64_t position(int axis) = 0;
    virtual uint64_t now_us() = 0;
    virtual const char* pen(bool down, double& wait_seconds) = 0;
    virtual bool pen_down() = 0;
    virtual bool resting() = 0;
    virtual void steps_made(uint64_t counts[2]) = 0;
    virtual void keep_fed() = 0;
};

// Moves sent to the planner since its last begin(), so feed hold can replay remaining steps.
struct MoveHistory {
    static constexpr uint32_t kSize = 512;  // power of two
    Move moves[kSize];
};

class MotionRunner {
public:
    static constexpr uint32_t kQueue = 512;     // moves, pauses and pen changes, power of two
    static constexpr uint32_t kFeedUs = 1000;   // keep_fed() cadence while segmenting
    static constexpr uint32_t kOpRoom = 128;    // an op is taken only with this much room
    static constexpr int kMaxSegments = kOpRoom - 2;

    enum class State { Idle, Running, Done, Failed };

    void set_history(MoveHistory* history) { history_ = history; }
    const char* begin(const Machine& m, const Limits& limits, JoinedOutput& out,
                      const gcode::Kinematics* kinematics = nullptr);
    // Execute one C1 binary op: nullptr, "busy" (try next poll), or an error string.
    const char* exec(const BinCartesianOp& op);
    void end();     // no more ops: run out what's queued, then Done
    void cancel();  // drop queued items, mark Failed ("stopped"); caller stops planner
    void reset();   // forget everything quietly; caller stops planner
    void poll();    // call often from main loop

    // Feed hold & exact resume
    bool hold();
    void resume();
    void stop_with(const char* error) {
        if (active()) fail(error);
    }

    State state() const { return state_; }
    bool active() const { return state_ == State::Running; }
    bool held() const { return held_; }
    bool idle() const;
    uint32_t room() const { return kQueue - (tail_ - head_); }
    uint32_t ops() const { return ops_; }
    uint32_t pushed() const { return pushed_; }
    void take_fingerprints(uint64_t& moves, uint64_t& steps);
    const char* error() const { return error_; }
    bool take_finished();

private:
    enum class Kind : uint8_t { Move, Pause, Pen };
    struct Item {
        Kind kind;
        bool down;
        double seconds;
        Move move;
    };
    const char* move_xy(bool rapid, double x, double y, bool has_feed, double feed_mm_min);
    bool stop_here(const Item& item) const { return item.kind != Kind::Move; }
    void push(const Item& item);
    void fail(const char* error);
    bool replaying() const { return history_ && h_sent_ != h_tail_; }
    void history_begin();
    void record(const Move& m);
    bool find_rest();

    JoinedOutput* out_ = nullptr;
    const gcode::Kinematics* kin_ = nullptr;
    gcode::WallPlotter wall_;
    int axes_ = 1;
    bool has_pen_ = false;
    bool pen_down_ = false;
    Limits limits_;
    real spm_[kMaxAxes] = {1, 1};
    real tops_[kMaxAxes] = {1, 1};
    real top_ = 1, path_speed_ = 0, max_path_speed_ = 60000;
    real feed_ = -1;  // mm/s, <0 before any feed
    double position_[kMaxAxes] = {0, 0};
    double offset_[kMaxAxes] = {0, 0};
    int64_t planned_[kMaxAxes] = {0, 0};

    Item items_[kQueue];
    uint32_t head_ = 0, tail_ = 0;
    double accel_ = 0, corner_ = 0, weight_ = 1;
    State state_ = State::Idle;
    bool ending_ = false, joined_ = false, overflow_ = false, finished_ = false;
    bool held_ = false, resume_ = false, stopping_ = false, waiting_ = false;
    uint64_t pause_until_ = 0, fed_us_ = 0;
    uint32_t ops_ = 0, pushed_ = 0;
    static constexpr uint64_t kFnvStart = 14695981039346656037ull;
    uint64_t fingerprint_ = kFnvStart, steps_fingerprint_ = kFnvStart;
    const char* error_ = nullptr;
    char msg_[96] = {};

    MoveHistory* history_ = nullptr;
    uint32_t h_head_ = 0, h_sent_ = 0, h_tail_ = 0;
    int64_t h_base_position_[2] = {0, 0};
    uint64_t h_base_steps_[2] = {0, 0};
};
}  // namespace motion
