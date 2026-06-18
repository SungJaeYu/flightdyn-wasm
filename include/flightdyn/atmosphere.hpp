// flightdyn/atmosphere.hpp
// International Standard Atmosphere (ISA): troposphere + isothermal stratosphere,
// ISA deviation (delta-T), density / speed-of-sound / density altitude.
//
// Convention: pressure is fixed by pressure altitude (ISA), unaffected by delta-T.
// delta-T shifts temperature and therefore density only.
//
// HLR-ATM-001..006 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_ATMOSPHERE_HPP
#define FLIGHTDYN_ATMOSPHERE_HPP

#include "units.hpp"
#include <cmath>

namespace fd {
namespace isa {

// ---- Standard constants (no magic numbers downstream) -----------------------
inline constexpr double P0    = 101325.0;     // Pa, sea-level pressure
inline constexpr double T0    = 288.15;       // K,  sea-level temperature
inline constexpr double L     = 0.0065;       // K/m, tropospheric lapse rate
inline constexpr double R     = 287.0528;     // J/(kg*K), specific gas constant (dry air)
inline constexpr double GAMMA = 1.4;          // adiabatic index
inline constexpr double G0    = 9.80665;      // m/s^2, standard gravity
inline constexpr double H_TROPOPAUSE = 11000.0; // m, geopotential altitude of tropopause

// Derived (RHO0 from P0/(R*T0) — not hard-coded).
inline constexpr double RHO0  = P0 / (R * T0);                 // ~1.225 kg/m^3
inline constexpr double T_TROPOPAUSE = T0 - L * H_TROPOPAUSE;  // 216.65 K
// Barometric exponent for the troposphere: g0/(L*R).
inline constexpr double TROPO_EXP = G0 / (L * R);             // ~5.25588

// Pressure at the tropopause (compile-time-ish; pow not constexpr pre-C++26).
inline double pressure_at_tropopause() noexcept {
    return P0 * std::pow(T_TROPOPAUSE / T0, TROPO_EXP);
}

// ---- Full atmospheric state at a pressure altitude --------------------------
struct State {
    Kelvin           temperature{T0};
    Pascal           pressure{P0};
    KgPerM3          density{RHO0};
    MetersPerSecond  speed_of_sound{0.0};
    double           theta{1.0};   // T/T0
    double           delta{1.0};   // p/P0
    double           sigma{1.0};   // rho/RHO0
};

// ISA temperature (K) at geopotential altitude h (m), no deviation.
inline double isa_temperature_k(double h_m) noexcept {
    if (h_m <= H_TROPOPAUSE) return T0 - L * h_m;
    return T_TROPOPAUSE;
}

// ISA pressure (Pa) at geopotential altitude h (m).
inline double isa_pressure_pa(double h_m) noexcept {
    if (h_m <= H_TROPOPAUSE) {
        return P0 * std::pow((T0 - L * h_m) / T0, TROPO_EXP);
    }
    const double p11 = pressure_at_tropopause();
    return p11 * std::exp(-G0 * (h_m - H_TROPOPAUSE) / (R * T_TROPOPAUSE));
}

// Atmosphere at a given pressure altitude with optional ISA deviation.
// delta_isa: temperature offset added on top of the standard temperature (K, same magnitude as degC).
inline State atmosphere(Feet pressure_altitude, double delta_isa_k = 0.0) noexcept {
    const double h = to_meters(pressure_altitude).value();
    const double t_isa = isa_temperature_k(h);
    const double t = t_isa + delta_isa_k;
    const double p = isa_pressure_pa(h);      // fixed by pressure altitude only
    const double rho = p / (R * t);
    State s;
    s.temperature    = Kelvin(t);
    s.pressure       = Pascal(p);
    s.density        = KgPerM3(rho);
    s.speed_of_sound = MetersPerSecond(std::sqrt(GAMMA * R * t));
    s.theta = t / T0;
    s.delta = p / P0;
    s.sigma = rho / RHO0;
    return s;
}

// Density altitude (ft): the ISA altitude whose standard density equals the
// actual density. Closed-form tropospheric inversion (valid below tropopause).
//   sigma = (1 - L*h/T0)^(TROPO_EXP - 1)
//   h = (T0/L) * (1 - sigma^(1/(TROPO_EXP - 1)))
inline Feet density_altitude(KgPerM3 density) noexcept {
    const double sigma = density.value() / RHO0;
    const double n = TROPO_EXP - 1.0;
    const double h = (T0 / L) * (1.0 - std::pow(sigma, 1.0 / n));
    return to_feet(Meters(h));
}

} // namespace isa
} // namespace fd

#endif // FLIGHTDYN_ATMOSPHERE_HPP
