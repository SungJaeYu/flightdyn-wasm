// flightdyn/attitude.hpp
// Euler 3-2-1 (yaw psi -> pitch theta -> roll phi) -> body<->NED DCM -> quaternion.
//
// Frames: body FRD (X fwd / Y right / Z down), navigation NED.
// R_nb maps body -> NED (R_nb * v_body = v_ned). Its columns are the body axes
// projected into NED. Identity at zero attitude.
//
// HLR-ATT-001..004 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_ATTITUDE_HPP
#define FLIGHTDYN_ATTITUDE_HPP

#include "units.hpp"
#include <cmath>

namespace fd {
namespace attitude {

// Row-major 3x3 matrix.
struct Mat3 {
    double m[3][3]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    constexpr double operator()(int r, int c) const noexcept { return m[r][c]; }

    Vec3 operator*(const Vec3& v) const noexcept {
        return {m[0][0] * v.n + m[0][1] * v.e + m[0][2] * v.d,
                m[1][0] * v.n + m[1][1] * v.e + m[1][2] * v.d,
                m[2][0] * v.n + m[2][1] * v.e + m[2][2] * v.d};
    }
    Mat3 transpose() const noexcept {
        Mat3 t;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) t.m[r][c] = m[c][r];
        return t;
    }
};

struct Quaternion {
    double w{1.0}, x{0.0}, y{0.0}, z{0.0};
    double norm() const noexcept { return std::sqrt(w * w + x * x + y * y + z * z); }
};

// Body -> NED DCM from Euler 3-2-1 angles.
inline Mat3 dcm_body_to_ned(Radians roll, Radians pitch, Radians yaw) noexcept {
    const double sphi = fd::sin(roll),  cphi = fd::cos(roll);
    const double sth  = fd::sin(pitch), cth  = fd::cos(pitch);
    const double spsi = fd::sin(yaw),   cpsi = fd::cos(yaw);
    Mat3 R;
    R.m[0][0] = cth * cpsi;
    R.m[0][1] = sphi * sth * cpsi - cphi * spsi;
    R.m[0][2] = cphi * sth * cpsi + sphi * spsi;
    R.m[1][0] = cth * spsi;
    R.m[1][1] = sphi * sth * spsi + cphi * cpsi;
    R.m[1][2] = cphi * sth * spsi - sphi * cpsi;
    R.m[2][0] = -sth;
    R.m[2][1] = sphi * cth;
    R.m[2][2] = cphi * cth;
    return R;
}

// NED -> body DCM is the transpose.
inline Mat3 dcm_ned_to_body(Radians roll, Radians pitch, Radians yaw) noexcept {
    return dcm_body_to_ned(roll, pitch, yaw).transpose();
}

// Quaternion (Hamilton, body->NED, ZYX) from Euler 3-2-1. Unit norm by construction.
inline Quaternion quaternion_from_euler(Radians roll, Radians pitch, Radians yaw) noexcept {
    const double cr = std::cos(roll.value()  * 0.5), sr = std::sin(roll.value()  * 0.5);
    const double cp = std::cos(pitch.value() * 0.5), sp = std::sin(pitch.value() * 0.5);
    const double cy = std::cos(yaw.value()   * 0.5), sy = std::sin(yaw.value()   * 0.5);
    Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

} // namespace attitude
} // namespace fd

#endif // FLIGHTDYN_ATTITUDE_HPP
