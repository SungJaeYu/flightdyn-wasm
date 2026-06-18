// flightdyn/navigation.hpp
// Wind triangle: ground speed, track, drift, vertical speed, FPA, head/cross wind.
//
// Assumptions: AoA = sideslip = 0 -> the velocity vector lies along the nose,
// FPA = pitch, horizontal track-through-air = heading. Horizontal wind only.
// Wind direction follows the FROM convention (wind blows FROM that bearing).
//
// HLR-NAV-001..006 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_NAVIGATION_HPP
#define FLIGHTDYN_NAVIGATION_HPP

#include "units.hpp"
#include <cmath>

namespace fd {
namespace nav {

// Normalize an angle to [0, 360) degrees.
inline Degrees wrap_360(Degrees d) noexcept {
    double v = std::fmod(d.value(), 360.0);
    if (v < 0.0) v += 360.0;
    return Degrees(v);
}
// Normalize an angle to (-180, 180] degrees.
inline Degrees wrap_180(Degrees d) noexcept {
    double v = std::fmod(d.value() + 180.0, 360.0);
    if (v <= 0.0) v += 360.0;
    return Degrees(v - 180.0);
}

struct GroundTrack {
    Knots          ground_speed{0.0};
    Degrees        track{0.0};
    Degrees        drift{0.0};          // track - heading, (-180,180]
    Degrees        fpa{0.0};            // flight path angle == pitch
    FeetPerMinute  vertical_speed{0.0}; // + climb
    Knots          headwind{0.0};       // + headwind, - tailwind
    Knots          crosswind{0.0};      // + from the right
};

// Solve the wind triangle.
//   tas       : true airspeed
//   heading   : nose bearing (== air-track, AoA/sideslip 0)
//   pitch     : == FPA
//   wind_from : bearing the wind blows FROM
//   wind_speed: horizontal wind magnitude
inline GroundTrack wind_triangle(Knots tas, Degrees heading, Degrees pitch,
                                 Degrees wind_from, Knots wind_speed) noexcept {
    const Radians hdg = to_radians(heading);
    const Radians fpa = to_radians(pitch);

    // Velocity through the air: horizontal component reduced by climb angle.
    const double v_h = tas.value() * fd::cos(fpa);
    const double air_n = v_h * fd::cos(hdg);
    const double air_e = v_h * fd::sin(hdg);

    // Wind velocity vector: FROM bearing -> blows toward (from + 180).
    const Radians wf = to_radians(wind_from);
    const double wind_n = -wind_speed.value() * fd::cos(wf);
    const double wind_e = -wind_speed.value() * fd::sin(wf);

    const double g_n = air_n + wind_n;
    const double g_e = air_e + wind_e;

    GroundTrack out;
    out.ground_speed   = Knots(std::sqrt(g_n * g_n + g_e * g_e));
    out.track          = wrap_360(to_degrees(Radians(std::atan2(g_e, g_n))));
    out.drift          = wrap_180(out.track - heading);
    out.fpa            = pitch;
    out.vertical_speed = to_fpm(Knots(tas.value() * fd::sin(fpa)));

    // Components relative to the nose. wind_from - heading: 0 => pure headwind.
    const Radians rel = to_radians(wind_from - heading);
    out.headwind  = Knots(wind_speed.value() * fd::cos(rel));
    out.crosswind = Knots(wind_speed.value() * fd::sin(rel)); // + from the right
    return out;
}

} // namespace nav
} // namespace fd

#endif // FLIGHTDYN_NAVIGATION_HPP
