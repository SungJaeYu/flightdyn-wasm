// flightdyn/units.hpp
// Strongly-typed units + Vec3(NED). Header-only, no heap, no exceptions, constexpr-friendly.
//
// Goal: make unit-confusion a compile error. A Knots cannot be passed where a Feet
// is expected. Conversions between physically-comparable units are explicit free
// functions (to_meters(), to_si(), ...). User-defined literals: 220.0_kt, 35000.0_ft, 8.0_deg.
//
// HLR-UNIT-001..005 (see REQUIREMENTS.md).
#ifndef FLIGHTDYN_UNITS_HPP
#define FLIGHTDYN_UNITS_HPP

#include <cmath>

namespace fd {

// ---- Generic tagged quantity -------------------------------------------------
// A double wrapped with a phantom Tag. Same-tag arithmetic only; cross-tag mixing
// fails to compile. Scalar multiply/divide allowed for convenience.
template <class Tag>
class Quantity {
public:
    constexpr Quantity() noexcept : v_(0.0) {}
    constexpr explicit Quantity(double v) noexcept : v_(v) {}

    constexpr double value() const noexcept { return v_; }

    constexpr Quantity operator+(Quantity o) const noexcept { return Quantity(v_ + o.v_); }
    constexpr Quantity operator-(Quantity o) const noexcept { return Quantity(v_ - o.v_); }
    constexpr Quantity operator-() const noexcept { return Quantity(-v_); }
    constexpr Quantity operator*(double s) const noexcept { return Quantity(v_ * s); }
    constexpr Quantity operator/(double s) const noexcept { return Quantity(v_ / s); }
    // Same-tag ratio is dimensionless.
    constexpr double operator/(Quantity o) const noexcept { return v_ / o.v_; }

    constexpr bool operator==(Quantity o) const noexcept { return v_ == o.v_; }
    constexpr bool operator!=(Quantity o) const noexcept { return v_ != o.v_; }
    constexpr bool operator<(Quantity o) const noexcept { return v_ < o.v_; }
    constexpr bool operator>(Quantity o) const noexcept { return v_ > o.v_; }
    constexpr bool operator<=(Quantity o) const noexcept { return v_ <= o.v_; }
    constexpr bool operator>=(Quantity o) const noexcept { return v_ >= o.v_; }

private:
    double v_;
};

template <class Tag>
constexpr Quantity<Tag> operator*(double s, Quantity<Tag> q) noexcept {
    return Quantity<Tag>(s * q.value());
}

// ---- Tags & aliases ----------------------------------------------------------
struct KnotsTag;        using Knots          = Quantity<KnotsTag>;
struct FeetTag;         using Feet           = Quantity<FeetTag>;
struct RadiansTag;      using Radians        = Quantity<RadiansTag>;
struct DegreesTag;      using Degrees        = Quantity<DegreesTag>;
struct CelsiusTag;      using Celsius        = Quantity<CelsiusTag>;
// SI internals (also strongly typed so the core never mixes them up).
struct MetersTag;       using Meters         = Quantity<MetersTag>;
struct MpsTag;          using MetersPerSecond= Quantity<MpsTag>;
struct KelvinTag;       using Kelvin         = Quantity<KelvinTag>;
struct PascalTag;       using Pascal         = Quantity<PascalTag>;
struct DensityTag;      using KgPerM3        = Quantity<DensityTag>;
struct FpmTag;          using FeetPerMinute  = Quantity<FpmTag>;

// ---- Exact conversion factors ------------------------------------------------
namespace conv {
inline constexpr double FT_PER_M    = 1.0 / 0.3048;       // 0.3048 m == 1 ft (exact)
inline constexpr double M_PER_FT    = 0.3048;
inline constexpr double MPS_PER_KT  = 1852.0 / 3600.0;    // 1 nm == 1852 m (exact)
inline constexpr double KT_PER_MPS  = 3600.0 / 1852.0;
inline constexpr double PI          = 3.14159265358979323846;
inline constexpr double DEG_PER_RAD = 180.0 / PI;
inline constexpr double RAD_PER_DEG = PI / 180.0;
inline constexpr double C_TO_K      = 273.15;
inline constexpr double FPM_PER_KT  = 6076.11549 / 60.0;  // ft per nm / (min per h)
} // namespace conv

// ---- Explicit conversions ----------------------------------------------------
constexpr Meters         to_meters(Feet f)            noexcept { return Meters(f.value() * conv::M_PER_FT); }
constexpr Feet           to_feet(Meters m)            noexcept { return Feet(m.value() * conv::FT_PER_M); }
constexpr MetersPerSecond to_si(Knots k)              noexcept { return MetersPerSecond(k.value() * conv::MPS_PER_KT); }
constexpr Knots          to_knots(MetersPerSecond v)  noexcept { return Knots(v.value() * conv::KT_PER_MPS); }
constexpr Radians        to_radians(Degrees d)        noexcept { return Radians(d.value() * conv::RAD_PER_DEG); }
constexpr Degrees        to_degrees(Radians r)        noexcept { return Degrees(r.value() * conv::DEG_PER_RAD); }
constexpr Kelvin         to_kelvin(Celsius c)         noexcept { return Kelvin(c.value() + conv::C_TO_K); }
constexpr Celsius        to_celsius(Kelvin k)         noexcept { return Celsius(k.value() - conv::C_TO_K); }
constexpr FeetPerMinute  to_fpm(Knots k)              noexcept { return FeetPerMinute(k.value() * conv::FPM_PER_KT); }

// Trig helpers that consume strong angles.
inline double sin(Radians r) noexcept { return std::sin(r.value()); }
inline double cos(Radians r) noexcept { return std::cos(r.value()); }
inline double tan(Radians r) noexcept { return std::tan(r.value()); }

// ---- Vec3 in NED (North, East, Down) ----------------------------------------
struct Vec3 {
    double n{0.0};
    double e{0.0};
    double d{0.0};

    constexpr Vec3() = default;
    constexpr Vec3(double n_, double e_, double d_) noexcept : n(n_), e(e_), d(d_) {}

    constexpr Vec3 operator+(const Vec3& o) const noexcept { return {n + o.n, e + o.e, d + o.d}; }
    constexpr Vec3 operator-(const Vec3& o) const noexcept { return {n - o.n, e - o.e, d - o.d}; }
    constexpr Vec3 operator*(double s) const noexcept { return {n * s, e * s, d * s}; }

    constexpr double dot(const Vec3& o) const noexcept { return n * o.n + e * o.e + d * o.d; }
    constexpr Vec3 cross(const Vec3& o) const noexcept {
        return {e * o.d - d * o.e, d * o.n - n * o.d, n * o.e - e * o.n};
    }
    double norm() const noexcept { return std::sqrt(dot(*this)); }
};

constexpr Vec3 operator*(double s, const Vec3& v) noexcept { return v * s; }

// ---- User-defined literals ---------------------------------------------------
inline namespace literals {
constexpr Knots   operator""_kt  (long double v) noexcept { return Knots(static_cast<double>(v)); }
constexpr Knots   operator""_kt  (unsigned long long v) noexcept { return Knots(static_cast<double>(v)); }
constexpr Feet    operator""_ft  (long double v) noexcept { return Feet(static_cast<double>(v)); }
constexpr Feet    operator""_ft  (unsigned long long v) noexcept { return Feet(static_cast<double>(v)); }
constexpr Degrees operator""_deg (long double v) noexcept { return Degrees(static_cast<double>(v)); }
constexpr Degrees operator""_deg (unsigned long long v) noexcept { return Degrees(static_cast<double>(v)); }
constexpr Radians operator""_rad (long double v) noexcept { return Radians(static_cast<double>(v)); }
constexpr Radians operator""_rad (unsigned long long v) noexcept { return Radians(static_cast<double>(v)); }
constexpr Celsius operator""_degC(long double v) noexcept { return Celsius(static_cast<double>(v)); }
constexpr Celsius operator""_degC(unsigned long long v) noexcept { return Celsius(static_cast<double>(v)); }
} // namespace literals

} // namespace fd

#endif // FLIGHTDYN_UNITS_HPP
