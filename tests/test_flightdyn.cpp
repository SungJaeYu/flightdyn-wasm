// tests/test_flightdyn.cpp
// GoogleTest suite. Each test names the HLR it traces to (see REQUIREMENTS.md).
#include "flightdyn/solver.hpp"

#include <gtest/gtest.h>
#include <cmath>

using namespace fd;
using namespace fd::literals;

// ---- Units (HLR-UNIT) -------------------------------------------------------
TEST(Units, LiteralsAndConversions) {  // HLR-UNIT-001, HLR-UNIT-002
    EXPECT_DOUBLE_EQ((220.0_kt).value(), 220.0);
    EXPECT_DOUBLE_EQ((35000.0_ft).value(), 35000.0);
    EXPECT_NEAR(to_meters(1000.0_ft).value(), 304.8, 1e-9);
    EXPECT_NEAR(to_si(100.0_kt).value(), 51.44444444, 1e-6);
    EXPECT_NEAR(to_radians(180.0_deg).value(), conv::PI, 1e-12);
    EXPECT_NEAR(to_kelvin(15.0_degC).value(), 288.15, 1e-12);
}

TEST(Units, Vec3Algebra) {  // HLR-UNIT-005
    Vec3 a{1, 0, 0}, b{0, 1, 0};
    EXPECT_DOUBLE_EQ(a.dot(b), 0.0);
    Vec3 c = a.cross(b);  // N x E = D
    EXPECT_NEAR(c.d, 1.0, 1e-12);
    EXPECT_NEAR(Vec3(3, 4, 0).norm(), 5.0, 1e-12);
}

// ---- Atmosphere (HLR-ATM) ---------------------------------------------------
TEST(Atmosphere, SeaLevelStandard) {  // HLR-ATM-001
    isa::State s = isa::atmosphere(0.0_ft);
    EXPECT_NEAR(s.temperature.value(), 288.15, 1e-9);
    EXPECT_NEAR(s.pressure.value(), 101325.0, 1e-6);
    EXPECT_NEAR(s.sigma, 1.0, 1e-9);
    EXPECT_NEAR(s.density.value(), isa::RHO0, 1e-12);
}

TEST(Atmosphere, Rho0IsDerived) {  // HLR-ATM-002
    EXPECT_NEAR(isa::RHO0, isa::P0 / (isa::R * isa::T0), 1e-15);
    EXPECT_NEAR(isa::RHO0, 1.225, 1e-3);
}

TEST(Atmosphere, TropopauseContinuity) {  // HLR-ATM-003
    const double eps = 1e-6;
    isa::State below = isa::atmosphere(to_feet(Meters(11000.0 - eps)));
    isa::State above = isa::atmosphere(to_feet(Meters(11000.0 + eps)));
    EXPECT_NEAR(below.temperature.value(), 216.65, 1e-3);
    EXPECT_NEAR(below.pressure.value(), above.pressure.value(), 1.0);
}

TEST(Atmosphere, IsaDeviationShiftsDensityNotPressure) {  // HLR-ATM-004
    isa::State std = isa::atmosphere(10000.0_ft, 0.0);
    isa::State hot = isa::atmosphere(10000.0_ft, 15.0);
    EXPECT_NEAR(std.pressure.value(), hot.pressure.value(), 1e-9);  // pressure fixed
    EXPECT_LT(hot.density.value(), std.density.value());            // hotter -> thinner
}

TEST(Atmosphere, DensityAltitudeSeaLevel) {  // HLR-ATM-005
    isa::State s = isa::atmosphere(0.0_ft);
    EXPECT_NEAR(isa::density_altitude(s.density).value(), 0.0, 1e-3);
}

TEST(Atmosphere, DensityAltitudeAboveOnHotDay) {  // HLR-ATM-006
    isa::State hot = isa::atmosphere(5000.0_ft, 20.0);
    EXPECT_GT(isa::density_altitude(hot.density).value(), 5000.0);
}

// ---- Airspeed (HLR-SPD) -----------------------------------------------------
TEST(Airspeed, SeaLevelTasEqualsCas) {  // HLR-SPD-001
    isa::State s = isa::atmosphere(0.0_ft);
    airspeed::Airspeeds a = airspeed::solve(250.0_kt, s);
    EXPECT_NEAR(a.tas.value(), 250.0, 1e-6);
    EXPECT_NEAR(a.eas.value(), 250.0, 1e-6);
    EXPECT_NEAR(a.compressibility_correction.value(), 0.0, 1e-9);
}

TEST(Airspeed, FL350Reference) {  // HLR-SPD-002, HLR-SPD-003
    isa::State s = isa::atmosphere(35000.0_ft);
    airspeed::Airspeeds a = airspeed::solve(272.0_kt, s);
    EXPECT_NEAR(a.mach, 0.80, 0.01);
    EXPECT_NEAR(a.tas.value(), 461.0, 3.0);
    EXPECT_GE(a.compressibility_correction.value(), 12.0);
    EXPECT_LE(a.compressibility_correction.value(), 18.0);
}

TEST(Airspeed, EasTemperatureIndependent) {  // HLR-SPD-004
    isa::State hot = isa::atmosphere(20000.0_ft, 20.0);
    isa::State cold = isa::atmosphere(20000.0_ft, -20.0);
    airspeed::Airspeeds h = airspeed::solve(280.0_kt, hot);
    airspeed::Airspeeds c = airspeed::solve(280.0_kt, cold);
    EXPECT_GT(h.tas.value(), c.tas.value());        // hot -> faster TAS
    EXPECT_NEAR(h.eas.value(), c.eas.value(), 1e-6); // EAS unchanged
}

// ---- Attitude (HLR-ATT) -----------------------------------------------------
TEST(Attitude, ZeroAttitudeIdentity) {  // HLR-ATT-001
    attitude::Mat3 R = attitude::dcm_body_to_ned(0.0_rad, 0.0_rad, 0.0_rad);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(R(r, c), r == c ? 1.0 : 0.0, 1e-12);
}

TEST(Attitude, DcmOrthonormal) {  // HLR-ATT-002
    attitude::Mat3 R = attitude::dcm_body_to_ned(
        to_radians(20.0_deg), to_radians(-15.0_deg), to_radians(70.0_deg));
    attitude::Mat3 RtR;  // R^T R should be identity
    attitude::Mat3 Rt = R.transpose();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double s = 0;
            for (int k = 0; k < 3; ++k) s += Rt(i, k) * R(k, j);
            RtR.m[i][j] = s;
        }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            EXPECT_NEAR(RtR(i, j), i == j ? 1.0 : 0.0, 1e-12);
}

TEST(Attitude, QuaternionUnitNorm) {  // HLR-ATT-003
    attitude::Quaternion q = attitude::quaternion_from_euler(
        to_radians(33.0_deg), to_radians(-12.0_deg), to_radians(200.0_deg));
    EXPECT_NEAR(q.norm(), 1.0, 1e-12);
}

TEST(Attitude, NoseProjection) {  // HLR-ATT-004
    // Pure yaw 90deg: body X (nose) maps to NED East.
    attitude::Mat3 R = attitude::dcm_body_to_ned(0.0_rad, 0.0_rad, to_radians(90.0_deg));
    Vec3 nose_ned = R * Vec3{1, 0, 0};
    EXPECT_NEAR(nose_ned.n, 0.0, 1e-12);
    EXPECT_NEAR(nose_ned.e, 1.0, 1e-12);
}

// ---- Navigation (HLR-NAV) ---------------------------------------------------
TEST(Navigation, PureHeadwind) {  // HLR-NAV-001, HLR-NAV-005
    nav::GroundTrack gt = nav::wind_triangle(300.0_kt, 0.0_deg, 0.0_deg, 0.0_deg, 40.0_kt);
    EXPECT_NEAR(gt.ground_speed.value(), 260.0, 1e-6);
    EXPECT_NEAR(gt.headwind.value(), 40.0, 1e-6);
    EXPECT_NEAR(gt.drift.value(), 0.0, 1e-9);
}

TEST(Navigation, PureTailwind) {  // HLR-NAV-001
    nav::GroundTrack gt = nav::wind_triangle(300.0_kt, 0.0_deg, 0.0_deg, 180.0_deg, 40.0_kt);
    EXPECT_NEAR(gt.ground_speed.value(), 340.0, 1e-6);
    EXPECT_NEAR(gt.headwind.value(), -40.0, 1e-6);
}

TEST(Navigation, LeftWindRightDrift) {  // HLR-NAV-002, HLR-NAV-006
    // Heading 090, wind FROM 000 == from the left.
    nav::GroundTrack gt = nav::wind_triangle(200.0_kt, 90.0_deg, 0.0_deg, 0.0_deg, 30.0_kt);
    EXPECT_GT(gt.drift.value(), 0.0);        // pushed to the right
    EXPECT_LT(gt.crosswind.value(), 0.0);    // crosswind from the left (negative)
}

TEST(Navigation, ClimbVerticalSpeed) {  // HLR-NAV-003, HLR-NAV-004
    nav::GroundTrack gt = nav::wind_triangle(254.0_kt, 0.0_deg, 8.0_deg, 0.0_deg, 0.0_kt);
    EXPECT_NEAR(gt.vertical_speed.value(), 3580.0, 25.0);
    EXPECT_NEAR(gt.fpa.value(), 8.0, 1e-9);
    // Horizontal ground speed is reduced by the climb angle.
    EXPECT_NEAR(gt.ground_speed.value(), 254.0 * std::cos(8.0 * conv::RAD_PER_DEG), 1e-6);
}

// ---- Solver (HLR-SOL) -------------------------------------------------------
TEST(Solver, EndToEndFL350) {  // HLR-SOL-001, HLR-SOL-002
    FlightInputs in;
    in.pressure_altitude_ft = 35000.0;
    in.cas_kt = 272.0;
    in.heading_deg = 90.0;
    in.pitch_deg = 2.0;
    in.wind_from_deg = 270.0;  // tailwind on a 090 heading
    in.wind_speed_kt = 50.0;
    FlightOutputs o = solve(in);
    EXPECT_NEAR(o.mach, 0.80, 0.01);
    EXPECT_NEAR(o.tas_kt, 461.0, 3.0);
    EXPECT_GT(o.ground_speed_kt, o.tas_kt);  // tailwind speeds us up
    EXPECT_NEAR(o.quat[0] * o.quat[0] + o.quat[1] * o.quat[1] +
                o.quat[2] * o.quat[2] + o.quat[3] * o.quat[3], 1.0, 1e-12);
}

TEST(Solver, ZeroAttitudeDcmIdentityFlattened) {  // HLR-SOL-003
    FlightInputs in;  // all zero attitude
    FlightOutputs o = solve(in);
    const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int i = 0; i < 9; ++i) EXPECT_NEAR(o.dcm[i], I[i], 1e-12);
}
