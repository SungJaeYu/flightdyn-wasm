// examples/validate.cpp
// Dependency-free native validation of the spec's reference values.
// Build: g++ -std=c++17 -Wall -Wextra -Wpedantic -Iinclude examples/validate.cpp -o build/validate
// Prints "N failures" and exits non-zero if any check fails.
#include "flightdyn/solver.hpp"

#include <cmath>
#include <cstdio>

using namespace fd;
using namespace fd::literals;

static int g_failures = 0;

static void check(bool ok, const char* what) {
    if (!ok) { std::printf("  FAIL: %s\n", what); ++g_failures; }
}
// approx within absolute tolerance
static void near(double got, double want, double tol, const char* what) {
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) std::printf("  FAIL: %s  got=%.6f want=%.6f tol=%.6f\n", what, got, want, tol);
    if (!ok) ++g_failures;
}
static void between(double got, double lo, double hi, const char* what) {
    const bool ok = got >= lo && got <= hi;
    if (!ok) std::printf("  FAIL: %s  got=%.6f range=[%.3f,%.3f]\n", what, got, lo, hi);
    if (!ok) ++g_failures;
}

int main() {
    // --- Sea-level ISA: T 288.15K, p 101325Pa, sigma 1.0, TAS==CAS, comp corr 0 ---
    {
        FlightInputs in;
        in.cas_kt = 250.0;
        FlightOutputs o = solve(in);
        near(o.temperature_c, 15.0, 1e-6, "SL temperature 15C");
        near(o.pressure_pa, 101325.0, 1e-3, "SL pressure 101325Pa");
        near(o.sigma, 1.0, 1e-9, "SL sigma 1.0");
        near(o.tas_kt, 250.0, 1e-6, "SL TAS == CAS");
        near(o.eas_kt, 250.0, 1e-6, "SL EAS == CAS");
        near(o.compressibility_correction_kt, 0.0, 1e-9, "SL compressibility correction 0");
        near(o.density_altitude_ft, 0.0, 1e-3, "SL density altitude 0");
    }

    // --- FL350 / ISA / CAS272 -> M~0.80, TAS~461kt, comp corr 12..18kt ---
    {
        FlightInputs in;
        in.pressure_altitude_ft = 35000.0;
        in.cas_kt = 272.0;
        FlightOutputs o = solve(in);
        near(o.mach, 0.80, 0.01, "FL350 Mach ~0.80");
        near(o.tas_kt, 461.0, 3.0, "FL350 TAS ~461kt");
        between(o.compressibility_correction_kt, 12.0, 18.0, "FL350 comp corr 12..18kt");
    }

    // --- 8deg climb / TAS~254 -> VS ~ +3580 fpm, FPA = 8deg ---
    {
        // Drive navigation directly so TAS is exactly 254 (CAS->TAS already trusted above).
        nav::GroundTrack gt = nav::wind_triangle(254.0_kt, 0.0_deg, 8.0_deg, 0.0_deg, 0.0_kt);
        near(gt.vertical_speed.value(), 3580.0, 25.0, "8deg climb VS ~+3580 fpm");
        near(gt.fpa.value(), 8.0, 1e-9, "FPA == pitch 8deg");
    }

    // --- hot(+20C) TAS > cold(-20C) TAS, EAS temperature-independent ---
    {
        FlightInputs base; base.pressure_altitude_ft = 20000.0; base.cas_kt = 280.0;
        FlightInputs hot = base; hot.delta_isa_c = 20.0;
        FlightInputs cold = base; cold.delta_isa_c = -20.0;
        FlightOutputs h = solve(hot), c = solve(cold);
        check(h.tas_kt > c.tas_kt, "hot TAS > cold TAS");
        near(h.eas_kt, c.eas_kt, 1e-6, "EAS temperature-independent");
    }

    // --- attitude: zero-attitude DCM identity, arbitrary quaternion unit norm ---
    {
        attitude::Mat3 I = attitude::dcm_body_to_ned(0.0_rad, 0.0_rad, 0.0_rad);
        for (int r = 0; r < 3; ++r)
            for (int col = 0; col < 3; ++col)
                near(I(r, col), r == col ? 1.0 : 0.0, 1e-12, "zero-attitude DCM identity");
        attitude::Quaternion q = attitude::quaternion_from_euler(
            to_radians(20.0_deg), to_radians(-10.0_deg), to_radians(140.0_deg));
        near(q.norm(), 1.0, 1e-12, "quaternion unit norm");
    }

    // --- wind: pure headwind GS = TAS - wind; left wind -> right (positive) drift ---
    {
        // Pure headwind: heading 0, wind FROM 0 (straight ahead).
        nav::GroundTrack hw = nav::wind_triangle(300.0_kt, 0.0_deg, 0.0_deg, 0.0_deg, 40.0_kt);
        near(hw.ground_speed.value(), 260.0, 1e-6, "pure headwind GS = TAS - wind");
        near(hw.headwind.value(), 40.0, 1e-6, "pure headwind component = wind");
        // Left wind: heading 90, wind FROM 0 (from the left of a 090 heading).
        nav::GroundTrack lw = nav::wind_triangle(200.0_kt, 90.0_deg, 0.0_deg, 0.0_deg, 30.0_kt);
        check(lw.drift.value() > 0.0, "left wind -> positive (right) drift");
        check(lw.crosswind.value() < 0.0, "left wind -> crosswind from the left (negative)");
    }

    std::printf("%d failures\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
