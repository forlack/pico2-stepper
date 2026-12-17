#pragma once
// Wall (string) plotter kinematics: two motors wind cords that hang the pen from two anchor
// points (where each cord leaves its spool). `kinematics: wallplotter` in the config.
//
// G-code X/Y are mm from the home point, the pen's place when the board starts or is
// zeroed. Anchors are given from home too, as in FluidNC. A motor's position is its cord's
// length minus that cord's length at home, so position 0 on both motors is the pen at home.
// Lines are cut into pieces of at most segment_length mm. The pen must stay below both
// anchors and between them. host/gcode.py has the same maths, line for line, so the PC
// check and the cross test agree to the bit: keep them in step. Plain C++.
#include "kinematics.hpp"

namespace gcode {
class WallPlotter : public Kinematics {
public:
    // left and right: {x, y} of each anchor from home, mm. segment: mm.
    WallPlotter(const double left[2], const double right[2], double segment);
    WallPlotter() : WallPlotter(kLeft, kRight, 2) {}

    bool linear() const override { return false; }
    int segments(const real from[], const real to[], int axes) const override;
    bool to_motors(const real xy[], real motors[], int axes) const override;
    void from_motors(const real motors[], real xy[], int axes) const override;

private:
    static constexpr double kLeft[2] = {-300, 400}, kRight[2] = {300, 400};
    real left_[2], right_[2], segment_;
    real home_[2];  // each cord's length at home
};
}  // namespace gcode
