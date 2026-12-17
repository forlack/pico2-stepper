#include "wall_plotter.hpp"

#include <cmath>

namespace gcode {
namespace {
// sqrt of the sum of squares, not hypot: gcode.py does the same, and sqrt is exact to the
// last bit on every platform, so both give the same numbers.
real length(real dx, real dy) { return std::sqrt(dx * dx + dy * dy); }
}  // namespace

WallPlotter::WallPlotter(const double left[2], const double right[2], double segment)
    : left_{real(left[0]), real(left[1])}, right_{real(right[0]), real(right[1])}, segment_(real(segment)) {
    home_[0] = length(0 - left_[0], 0 - left_[1]);
    home_[1] = length(0 - right_[0], 0 - right_[1]);
}

int WallPlotter::segments(const real from[], const real to[], int) const {
    // A hair over a whole number of pieces isn't one more.
    const real pieces = length(to[0] - from[0], to[1] - from[1]) / segment_;
    return static_cast<int>(std::ceil(pieces - real(1e-4)));
}

bool WallPlotter::to_motors(const real xy[], real motors[], int) const {
    const real x = xy[0], y = xy[1];
    if (!(x > left_[0] && x < right_[0] && y < left_[1] && y < right_[1])) return false;
    motors[0] = length(x - left_[0], y - left_[1]) - home_[0];
    motors[1] = length(x - right_[0], y - right_[1]) - home_[1];
    return true;
}

void WallPlotter::from_motors(const real motors[], real xy[], int) const {
    // Where the two cords' circles meet, below the line through the anchors.
    const real l1 = motors[0] + home_[0], l2 = motors[1] + home_[1];
    real ux = right_[0] - left_[0], uy = right_[1] - left_[1];
    const real d = length(ux, uy);
    ux = ux / d;
    uy = uy / d;
    const real a = (l1 * l1 - l2 * l2 + d * d) / (2 * d);
    const real h = std::sqrt(std::fmax(real(0), l1 * l1 - a * a));
    xy[0] = left_[0] + a * ux + h * uy;
    xy[1] = left_[1] + a * uy - h * ux;
}
}  // namespace gcode
