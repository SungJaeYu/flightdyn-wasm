// flightdyn/solver.hpp
// Single entry point. FlightInputs / FlightOutputs are plain doubles (stable ABI
// for bindings); solve() drives the strongly-typed core and flattens the result.
//
// HLR-SOL-001..003 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_SOLVER_HPP
#define FLIGHTDYN_SOLVER_HPP

#include "units.hpp"
#include "atmosphere.hpp"
#include "airspeed.hpp"
#include "attitude.hpp"
#include "navigation.hpp"

namespace fd {

struct FlightInputs {
    double pressure_altitude_ft{0.0};
    double cas_kt{0.0};
    double delta_isa_c{0.0};   // ISA deviation (temperature offset, degC == K)
    double heading_deg{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};     // == FPA (AoA/sideslip 0)
    double wind_from_deg{0.0};
    double wind_speed_kt{0.0};
};

struct FlightOutputs {
    // Atmosphere
    double temperature_c{0.0};
    double pressure_pa{0.0};
    double density_kgm3{0.0};
    double density_altitude_ft{0.0};
    double speed_of_sound_kt{0.0};
    double sigma{0.0};
    // Airspeed
    double mach{0.0};
    double tas_kt{0.0};
    double eas_kt{0.0};
    double compressibility_correction_kt{0.0};
    // Navigation
    double ground_speed_kt{0.0};
    double track_deg{0.0};
    double drift_deg{0.0};
    double vertical_speed_fpm{0.0};
    double fpa_deg{0.0};
    double headwind_kt{0.0};
    double crosswind_kt{0.0};
    // Attitude
    double dcm[9]{};   // row-major body->NED
    double quat[4]{};  // w, x, y, z
    // Attitude quaternion as scalars (embind value_object can't bind raw arrays).
    double qw{0.0};
    double qx{0.0};
    double qy{0.0};
    double qz{0.0};
};

inline FlightOutputs solve(const FlightInputs& in) noexcept {
    const isa::State atm = isa::atmosphere(Feet(in.pressure_altitude_ft), in.delta_isa_c);
    const airspeed::Airspeeds spd = airspeed::solve(Knots(in.cas_kt), atm);
    const nav::GroundTrack gt = nav::wind_triangle(
        spd.tas, Degrees(in.heading_deg), Degrees(in.pitch_deg),
        Degrees(in.wind_from_deg), Knots(in.wind_speed_kt));

    const Radians roll  = to_radians(Degrees(in.roll_deg));
    const Radians pitch = to_radians(Degrees(in.pitch_deg));
    const Radians yaw   = to_radians(Degrees(in.heading_deg));
    const attitude::Mat3 R = attitude::dcm_body_to_ned(roll, pitch, yaw);
    const attitude::Quaternion q = attitude::quaternion_from_euler(roll, pitch, yaw);

    FlightOutputs out;
    out.temperature_c       = to_celsius(atm.temperature).value();
    out.pressure_pa         = atm.pressure.value();
    out.density_kgm3        = atm.density.value();
    out.density_altitude_ft = isa::density_altitude(atm.density).value();
    out.speed_of_sound_kt   = to_knots(atm.speed_of_sound).value();
    out.sigma               = atm.sigma;

    out.mach                          = spd.mach;
    out.tas_kt                        = spd.tas.value();
    out.eas_kt                        = spd.eas.value();
    out.compressibility_correction_kt = spd.compressibility_correction.value();

    out.ground_speed_kt    = gt.ground_speed.value();
    out.track_deg          = gt.track.value();
    out.drift_deg          = gt.drift.value();
    out.vertical_speed_fpm = gt.vertical_speed.value();
    out.fpa_deg            = gt.fpa.value();
    out.headwind_kt        = gt.headwind.value();
    out.crosswind_kt       = gt.crosswind.value();

    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) out.dcm[r * 3 + c] = R(r, c);
    out.quat[0] = q.w; out.quat[1] = q.x; out.quat[2] = q.y; out.quat[3] = q.z;
    out.qw = q.w; out.qx = q.x; out.qy = q.y; out.qz = q.z;
    return out;
}

} // namespace fd

#endif // FLIGHTDYN_SOLVER_HPP
