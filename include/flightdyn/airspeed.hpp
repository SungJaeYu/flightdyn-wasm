// flightdyn/airspeed.hpp
// Subsonic compressible airspeed chain: CAS -> EAS -> TAS, Mach, compressibility
// correction (CAS - EAS). Subsonic only (M < 1); M >= 1 is OUT OF MODEL.
//
// CAS is defined via sea-level impact pressure qc (compressible). Mach comes from
// qc and local static pressure. TAS = M * local a. EAS = TAS * sqrt(sigma) (exact).
//
// HLR-SPD-001..005 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_AIRSPEED_HPP
#define FLIGHTDYN_AIRSPEED_HPP

#include "units.hpp"
#include "atmosphere.hpp"
#include <cmath>

namespace fd {
namespace airspeed {

// Compressible-flow shorthands for gamma = 1.4.
inline constexpr double GM1_2   = (isa::GAMMA - 1.0) / 2.0;          // 0.2
inline constexpr double G_GM1   = isa::GAMMA / (isa::GAMMA - 1.0);   // 3.5
inline constexpr double GM1_G   = (isa::GAMMA - 1.0) / isa::GAMMA;   // 2/7
inline constexpr double TWO_GM1 = 2.0 / (isa::GAMMA - 1.0);          // 5

// Sea-level standard speed of sound (m/s).
inline double a0_mps() noexcept { return std::sqrt(isa::GAMMA * isa::R * isa::T0); }

// Impact (dynamic) pressure qc from CAS, using sea-level compressible relation:
//   qc = P0 * [ (1 + 0.2*(CAS/a0)^2)^3.5 - 1 ]
inline Pascal impact_pressure_from_cas(Knots cas) noexcept {
    const double m_cas = to_si(cas).value() / a0_mps();   // CAS expressed as a sea-level Mach
    const double ratio = std::pow(1.0 + GM1_2 * m_cas * m_cas, G_GM1) - 1.0;
    return Pascal(isa::P0 * ratio);
}

// Mach from impact pressure and local static pressure:
//   M = sqrt( 5 * [ (qc/p + 1)^(2/7) - 1 ] )
inline double mach_from_qc(Pascal qc, Pascal p_static) noexcept {
    const double r = qc.value() / p_static.value();
    return std::sqrt(TWO_GM1 * (std::pow(r + 1.0, GM1_G) - 1.0));
}

struct Airspeeds {
    Knots  cas{0.0};
    Knots  eas{0.0};
    Knots  tas{0.0};
    double mach{0.0};
    Knots  compressibility_correction{0.0}; // CAS - EAS
};

// Full chain at a given atmospheric state.
inline Airspeeds solve(Knots cas, const isa::State& atm) noexcept {
    const Pascal qc = impact_pressure_from_cas(cas);
    const double mach = mach_from_qc(qc, atm.pressure);
    const Knots tas = to_knots(MetersPerSecond(mach * atm.speed_of_sound.value()));
    const Knots eas = tas * std::sqrt(atm.sigma);
    Airspeeds out;
    out.cas  = cas;
    out.mach = mach;
    out.tas  = tas;
    out.eas  = eas;
    out.compressibility_correction = cas - eas;
    return out;
}

} // namespace airspeed
} // namespace fd

#endif // FLIGHTDYN_AIRSPEED_HPP
