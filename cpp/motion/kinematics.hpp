#pragma once
// Kinematics: where each motor must be for a point. G-code gives Cartesian mm; the motors
// travel "motor mm" (shaft turns x rotation_distance). Cartesian X/Y is one-to-one. A
// machine such as a wall plotter adds its own (cord lengths), and cuts each line into
// segments, because a straight line isn't straight for its motors. Plain C++.
namespace gcode {
constexpr int kMaxAxes = 2;

class Kinematics {
public:
    virtual ~Kinematics() = default;
    // True if motor mm are Cartesian mm (no segments, speeds unchanged).
    virtual bool linear() const { return true; }
    // How many pieces to cut a line into, at least 1.
    virtual int segments(const double from[], const double to[], int axes) const {
        (void)from, (void)to, (void)axes;
        return 1;
    }
    // False if the point can't be reached.
    virtual bool to_motors(const double xy[], double motors[], int axes) const {
        for (int i = 0; i < axes; ++i) motors[i] = xy[i];
        return true;
    }
    virtual void from_motors(const double motors[], double xy[], int axes) const {
        for (int i = 0; i < axes; ++i) xy[i] = motors[i];
    }
};
}  // namespace gcode
