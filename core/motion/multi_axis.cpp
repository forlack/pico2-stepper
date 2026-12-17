#include "multi_axis.hpp"

#include <algorithm>
#include <cmath>

#include "a2_packer_impl.hpp"

// ---- AxisReader ----

void AxisReader::begin(const PathQueue& queue, int axis, const PathConstants& constants) {
    queue_ = &queue;
    axis_ = axis;
    steps_.reset(constants);
    moving_ = false;
    next_ = stop_at_ = span_count_ = skip_ = 0;
    horizon_ = 0;
    span_ = done_ = {};
}

void AxisReader::limit(int64_t horizon) {
    horizon_ = horizon << kTimeBits;
    stop_at_ = next_ + kMaxMoves;
}

bool AxisReader::next(Span& out) {
    if (span_count_) {  // asking for another span means this one has all been used
        done_ = {span_.move, span_.used + span_count_};
        span_count_ = 0;
    }
    for (;;) {
        if (!moving_) {
            if (next_ == stop_at_ || next_ == queue_->head()) return false;
            const QueuedMove& move = (*queue_)[next_];
            if (move.start >= horizon_) return false;
            const int64_t x = move.x[axis_];
            steps_.set_position(x, nearest_step(x));
            steps_.start(move.plan, move.d[axis_], move.start, skip_);
            ++next_;
            skip_ = 0;
            moving_ = true;
        }
        const uint32_t used = steps_.used();
        if (steps_.next(out)) {
            span_ = {next_ - 1, used};
            span_count_ = out.count;
            return true;
        }
        moving_ = false;
    }
}

AxisReader::Place AxisReader::place(uint32_t index, int64_t when) {
    if (span_count_ && index > 0 && index < span_count_) return {span_.move, span_.used + index};
    // The moves between the last step used and `end` have no steps left to use before
    // the next span, so any that have started can be left behind.
    const bool unused = span_count_ && index == 0;
    Place p = span_count_ && index ? Place{span_.move, span_.used + index} : done_;
    const uint32_t end = unused ? span_.move + 1 : next_;
    while (p.move + 1 < end && (*queue_)[p.move + 1].start <= (when << kTimeBits)) {
        p = {p.move + 1, 0};
    }
    if (!span_count_ || unused) done_ = p;  // so this doesn't have to look again
    return p;
}

void AxisReader::restore(const Place& place) {
    steps_.clear();
    moving_ = false;
    next_ = place.move;
    skip_ = place.used;
    span_count_ = 0;
    span_ = done_ = place;
}

bool AxisReader::finished() const {
    // Check done() first. Once it's true, head() can't change. The path must also end
    // before the limit, or this would depend on whether look-ahead had got that far yet.
    return !moving_ && queue_->done() && next_ == queue_->head() &&
           (next_ == 0 || (*queue_)[next_ - 1].end < horizon_);
}

// ---- MultiAxis: setup ----

void MultiAxis::reset(const MotionConfig& c) {
    config_ = c;
    horizon_cycles_ = static_cast<int64_t>(kHorizonSeconds * c.clock_hz);
    wait_cycles_ = static_cast<int64_t>(kWaitSeconds * c.clock_hz);
    for (int i = 0; i < kAxes; ++i) {
        path_x_[i] = 0;
        axes_list_[i].position = 0;
    }
    stopping_ = Stopping::No;
    stop_time_ = 0;
    finished_ = false;
    reset_segment();
}

void MultiAxis::reset_segment() {
    queue_.begin();
    path_time_ = 0;
    planned_ = played_ = 0;
    for (int i = 0; i < axes_; ++i) {
        Axis& axis = axes_list_[i];
        axis.reader.begin(queue_, i, look_.constants());
        axis.packer.begin(config_, overhead_);
        axis.head = axis.tail = axis.packed = axis.read = axis.keep = 0;
        axis.done = axis.claimed = false;
    }
    look_claimed_ = false;
    paused_ = false;
}

void MultiAxis::begin(const AxisMove* moves, uint32_t count, uint32_t total, const MotionConfig& c) {
    live_ = false;
    look_.begin(moves, count, total, c);
    reset(c);
    finished_ = true;
}

void MultiAxis::begin_live(const MotionConfig& c) {
    live_ = true;
    look_.begin_live(c);
    reset(c);
    // At rest, so nothing is planned until start_segment().
    queue_.set_done(true);
    for (int i = 0; i < axes_; ++i) axes_list_[i].done = true;
}

void MultiAxis::start_segment() { reset_segment(); }

// ---- Live moves ----

bool MultiAxis::add(const AxisMove& move) {
    while (!try_claim(look_claimed_)) {}
    const bool added = live_ && !finished_ && look_.add(move);
    release(look_claimed_);
    return added;
}

void MultiAxis::finish() { finished_ = true; }

uint32_t MultiAxis::waiting() {
    while (!try_claim(look_claimed_)) {}
    const uint32_t waiting = look_.waiting();
    release(look_claimed_);
    return waiting;
}

// ---- Look-ahead ----

bool MultiAxis::can_look_ahead() const {
    if (queue_.done()) return false;
    const uint32_t head = queue_.head();
    uint32_t most_packed = 0;
    for (int i = 0; i < axes_; ++i) {
        // Packets that haven't been sent may need these moves again.
        if (head - axes_list_[i].keep.load(std::memory_order_acquire) >= PathQueue::kSize) return false;
        most_packed = std::max(most_packed, axes_list_[i].packed.load(std::memory_order_relaxed));
    }
    if (!live_) return true;
    // Fix live moves as late as possible, so that more can join them.
    const uint32_t ahead = static_cast<uint32_t>(
        (horizon_cycles_ + static_cast<int64_t>(0.004 * config_.clock_hz)) >> kSharedBits);
    return planned_.load(std::memory_order_relaxed) < most_packed + ahead;
}

// Fills in everything that follows from the speeds and distances.
void MultiAxis::finish_move(QueuedMove& move) {
    move.start = path_time_;
    for (int i = 0; i < kAxes; ++i) {
        move.x[i] = path_x_[i];
        path_x_[i] = add_distance(path_x_[i], move.d[i]);
    }
    path_time_ += move_duration(move.plan, look_.constants());
    move.end = path_time_;
}

// Changes a move for Stop, if needed. Braking as hard as allowed is never faster than
// the original plan from there on, so it keeps to every corner speed. False if the path
// ended before this move.
bool MultiAxis::brake(QueuedMove& move) {
    const PathConstants& k = look_.constants();
    PlannedMove& plan = move.plan;
    double distance = 0, speed2 = brake_speed2_;
    switch (stopping_) {
        case Stopping::No:
            return true;
        case Stopping::Stopped:
            return false;
        case Stopping::AtTime: {
            const int64_t into = (stop_time_ << kTimeBits) - path_time_;
            if (into >= move_duration(plan, k)) return true;  // Stop comes later
            const PathState s = path_state(plan, k, std::max<int64_t>(0, into));
            if (s.phase == 2) {  // it's already braking as hard as it can
                brake_speed2_ = plan.end2;
                stopping_ = plan.end2 > 0 ? Stopping::Braking : Stopping::Stopped;
                return true;
            }
            distance = s.distance;
            speed2 = s.speed2;
            if (s.phase == 0) plan.speed2 = static_cast<float>(speed2);  // stop speeding up
            break;
        }
        case Stopping::Braking:
            plan.entry2 = plan.speed2 = static_cast<float>(brake_speed2_);
            break;
    }
    const double end = distance + speed2 / (2 * k.accel);
    if (end < plan.length) {  // it stops partway along this move
        const float part = static_cast<float>(end / plan.length);
        plan.length = static_cast<float>(end);
        for (float& d : move.d) d *= part;
        brake_speed2_ = 0;
    } else {
        brake_speed2_ = std::max(0.0, speed2 - 2 * k.accel * (plan.length - distance));
    }
    plan.end2 = static_cast<float>(brake_speed2_);
    stopping_ = plan.end2 > 0 ? Stopping::Braking : Stopping::Stopped;
    if (plan.length <= 0) return false;
    plan.plan(k);
    return true;
}

bool MultiAxis::plan_move(QueuedMove& move) {
    if (stopping_ == Stopping::Stopped) return false;
    if (stopping_ == Stopping::Braking) {
        if (!look_.take(move.plan.length, move.d)) return false;
    } else if (!look_.next(move.plan, move.d)) {
        return false;
    }
    if (!brake(move)) return false;
    finish_move(move);
    return true;
}

// Needs the look-ahead claim.
bool MultiAxis::look_ahead() {
    bool any = false;
    for (int i = 0; i < 8 && can_look_ahead(); ++i) {
        const uint32_t head = queue_.head();
        if (!plan_move(queue_.slot(head))) {
            // Moves that Stop didn't need would otherwise start a new segment.
            if (stopping_ != Stopping::No) look_.clear();
            queue_.set_done(true);
            return true;
        }
        queue_.set_head(head + 1);
        // Rounded down, and after the move is in the queue, so it's never too late.
        planned_.store(static_cast<uint32_t>(path_time_ >> (kTimeBits + kSharedBits)),
                       std::memory_order_release);
        any = true;
    }
    return any;
}

// ---- Packing ----

bool MultiAxis::might_pack(const Axis& axis) const {
    if (axis.done.load(std::memory_order_acquire) ||
        axis.head.load(std::memory_order_relaxed) - axis.tail.load(std::memory_order_acquire) >= kRing) {
        return false;
    }
    const uint32_t packed = axis.packed.load(std::memory_order_acquire);
    if (static_cast<int64_t>(packed) << kSharedBits >=
        (static_cast<int64_t>(played_.load(std::memory_order_relaxed)) << kSharedBits) + queue_cycles_) {
        return false;
    }
    return queue_.done() ||
           queue_.head() - axis.read.load(std::memory_order_relaxed) > AxisReader::kMaxMoves ||
           planned_.load(std::memory_order_acquire) > packed + (horizon_cycles_ >> kSharedBits);
}

// Needs the axis's claim. Every move that the next packet could use must be known.
bool MultiAxis::can_pack(const Axis& axis) const {
    if (axis.done.load(std::memory_order_relaxed) ||
        axis.head.load(std::memory_order_relaxed) - axis.tail.load(std::memory_order_acquire) >= kRing) {
        return false;
    }
    const int64_t when = axis.packer.when();
    if (when >= (static_cast<int64_t>(played_.load(std::memory_order_relaxed)) << kSharedBits) + queue_cycles_) {
        return false;
    }
    // Check done() first. Once it's true, every move is already in the queue. Until then,
    // there must be more moves than it can read, so that it can't reach the end.
    return queue_.done() || queue_.head() - axis.reader.next_move() > AxisReader::kMaxMoves ||
           static_cast<int64_t>(planned_.load(std::memory_order_acquire)) << kSharedBits >=
               when + horizon_cycles_;
}

// Adds one packet. False if this axis has no more, or nothing could be added yet.
bool MultiAxis::pack_one(Axis& axis) {
    A2Packer& packer = axis.packer;
    const uint32_t head = axis.head.load(std::memory_order_relaxed);
    Packet& p = axis.ring[head % kRing];
    const int64_t when = packer.when(), base = when + overhead_;
    p.place = axis.reader.place(packer.index(), when);
    p.when = when;
    p.last_ideal = packer.last_ideal();
    p.position = axis.position;
    p.late = packer.late();
    p.forward = true;

    axis.reader.limit(when + horizon_cycles_);
    int64_t wait = 0;
    if (!packer.load_step(axis.reader)) {
        if (axis.reader.finished()) {
            axis.done.store(true, std::memory_order_release);
            return false;
        }
        // Leave at least 1 ms, because the next move could start with a step.
        wait = std::min(axis.reader.quiet_until() - base - wait_cycles_ / 10, wait_cycles_);
        // It used up its limit on tiny moves. The next try starts from there.
        if (wait < static_cast<int64_t>(config_.min_gap)) return true;
    } else if (packer.step_time() - base > wait_cycles_ + wait_cycles_ / 10) {
        // Leave at least 1 ms for the packet with the step in it.
        wait = wait_cycles_;
    }
    if (wait > 0) {
        p.count = 0;
        p.period = static_cast<uint32_t>(wait);
        packer.wait(p.period);
    } else {
        LinearPacket packet;
        if (!packer.next(axis.reader, packet)) return false;
        p.count = packet.count;
        p.period = packet.period;
        p.forward = packet.dir > 0;
        axis.position += packet.dir * static_cast<int64_t>(packet.count);
    }
    axis.head.store(head + 1, std::memory_order_release);
    return true;
}

void MultiAxis::publish(Axis& axis) {
    axis.read.store(axis.reader.next_move(), std::memory_order_relaxed);
    axis.packed.store(static_cast<uint32_t>(axis.packer.when() >> kSharedBits), std::memory_order_release);
}

// Needs the axis's claim.
bool MultiAxis::pack(Axis& axis) {
    bool any = false;
    for (uint32_t i = 0; i < kBatch && can_pack(axis); ++i) {
        const bool more = pack_one(axis);
        any = true;
        if (!more) break;
    }
    if (any) publish(axis);
    return any;
}

bool MultiAxis::work(uint32_t only) {
    for (;;) {
        if (paused_.load(std::memory_order_relaxed)) return false;
        int best = -1;
        uint32_t least = UINT32_MAX;
        for (int i = 0; i < axes_; ++i) {
            const Axis& axis = axes_list_[i];
            if (!(only & (1u << i)) || axis.claimed.load(std::memory_order_relaxed) || !might_pack(axis)) continue;
            const uint32_t packed = axis.packed.load(std::memory_order_relaxed);
            if (packed < least) {
                least = packed;
                best = i;
            }
        }
        // Look-ahead goes first if it's only just ahead of packing.
        const uint32_t margin = static_cast<uint32_t>((horizon_cycles_ * 3 / 2) >> kSharedBits);
        const bool urgent = best < 0 || planned_.load(std::memory_order_relaxed) < least + margin;
        if (urgent && (only & kLookAheadJob) && can_look_ahead() && try_claim(look_claimed_)) {
            const bool any = look_ahead();
            release(look_claimed_);
            if (any) return true;
        }
        if (best < 0) return false;
        Axis& axis = axes_list_[best];
        if (!try_claim(axis.claimed)) continue;  // another core has just taken it
        const bool any = pack(axis);
        release(axis.claimed);
        if (any) return true;
        only &= ~(1u << best);  // it isn't ready after all, so try the others
    }
}

void MultiAxis::set_played(int64_t cycles) {
    played_.store(static_cast<uint32_t>(cycles >> kSharedBits), std::memory_order_relaxed);
}

// ---- Output ----

const MultiAxis::Packet* MultiAxis::next_to_send(int i) const {
    const Axis& axis = axes_list_[i];
    const uint32_t tail = axis.tail.load(std::memory_order_relaxed);
    return tail == axis.head.load(std::memory_order_acquire) ? nullptr : &axis.ring[tail % kRing];
}

void MultiAxis::sent(int i) {
    Axis& axis = axes_list_[i];
    uint32_t tail = axis.tail.load(std::memory_order_relaxed);
    const uint32_t sent_from = axis.ring[tail % kRing].place.move;
    ++tail;
    // Stop can't go back before the next packet. If that hasn't been made yet, it can't
    // start before this one did. This must always move on, even if the ring keeps
    // emptying, or the queue of planned moves fills up and everything stops.
    const bool more = tail != axis.head.load(std::memory_order_acquire);
    axis.keep.store(more ? axis.ring[tail % kRing].place.move : sent_from, std::memory_order_release);
    axis.tail.store(tail, std::memory_order_release);
}

bool MultiAxis::axis_done(int i) const {
    const Axis& axis = axes_list_[i];
    // Check done first. Once it's true, head can't change.
    return axis.done.load(std::memory_order_acquire) &&
           axis.head.load(std::memory_order_acquire) == axis.tail.load(std::memory_order_acquire);
}

bool MultiAxis::segment_done() const {
    for (int i = 0; i < axes_; ++i) {
        if (!axis_done(i)) return false;
    }
    return true;
}

// ---- Stopping ----

void MultiAxis::claim_all() {
    paused_ = true;  // so no core starts another job
    while (!try_claim(look_claimed_)) {}
    for (int i = 0; i < axes_; ++i) {
        while (!try_claim(axes_list_[i].claimed)) {}
    }
}

void MultiAxis::release_all() {
    for (int i = 0; i < axes_; ++i) release(axes_list_[i].claimed);
    release(look_claimed_);
    paused_ = false;
}

void MultiAxis::stop() {
    claim_all();
    finished_ = true;
    if (segment_done()) {  // at rest
        look_.clear();
        queue_.set_done(true);
        release_all();
        return;
    }
    // Take back unsent packets. Each axis can then only change after its own last one.
    int64_t latest = 0;
    uint32_t oldest = queue_.head();
    for (int i = 0; i < axes_; ++i) {
        Axis& axis = axes_list_[i];
        // Every step it had has been sent. Its reader is at the end of the planned moves,
        // which may be about to get shorter, so it must not read any more.
        if (axis_done(i)) {
            latest = std::max(latest, axis.packer.when());
            continue;
        }
        const uint32_t tail = axis.tail.load(std::memory_order_relaxed);
        if (tail != axis.head.load(std::memory_order_relaxed)) {
            const Packet& p = axis.ring[tail % kRing];
            axis.reader.restore(p.place);
            axis.packer.restore(p.when, p.last_ideal, p.late);
            axis.position = p.position;
            axis.head.store(tail, std::memory_order_relaxed);
        } else {
            // Nothing to take back, but it may have read moves that are about to change.
            axis.reader.restore(axis.reader.place(axis.packer.index(), axis.packer.when()));
            axis.packer.restore(axis.packer.when(), axis.packer.last_ideal(), axis.packer.late());
        }
        axis.done.store(false, std::memory_order_relaxed);
        latest = std::max(latest, axis.packer.when());
        oldest = std::min(oldest, axis.reader.next_move());
    }
    // Steps can be early, so leave enough time that every step sent was due before this.
    stop_time_ = latest + 2 * static_cast<int64_t>(config_.tolerance) + 1000;
    stopping_ = Stopping::AtTime;

    // Change the moves that are already planned, from the one at stop_time_ onwards.
    const uint32_t head = queue_.head();
    uint32_t i = oldest;
    while (i != head && queue_[i].end <= (stop_time_ << kTimeBits)) ++i;
    const bool was_done = queue_.done();
    if (i != head) {
        path_time_ = queue_[i].start;
        for (int a = 0; a < kAxes; ++a) path_x_[a] = queue_[i].x[a];
        while (i != head && brake(queue_.slot(i))) {
            finish_move(queue_.slot(i));
            ++i;
            if (stopping_ == Stopping::Stopped) break;
        }
        queue_.set_head(i);
    }
    // If it's still moving, look-ahead carries on braking when it next runs.
    // Otherwise, drop the rest, including any live moves waiting for the next segment.
    const bool done = stopping_ == Stopping::Stopped || was_done;
    if (done) look_.clear();
    queue_.set_done(done);
    planned_ = static_cast<uint32_t>(path_time_ >> (kTimeBits + kSharedBits));
    for (int a = 0; a < axes_; ++a) {
        publish(axes_list_[a]);
        axes_list_[a].keep = axes_list_[a].reader.next_move();
    }
    release_all();
}

void MultiAxis::cancel() {
    claim_all();
    finished_ = true;
    look_.clear();
    queue_.set_done(true);
    for (int i = 0; i < axes_; ++i) {
        axes_list_[i].tail.store(axes_list_[i].head.load());
        axes_list_[i].done = true;
    }
    release_all();
}
