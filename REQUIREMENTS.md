# REQUIREMENTS — flightdyn

High-Level Requirements (HLR). Every behavior is specified here, implemented by a
named function, and traced to a test. "Function" paths are `header :: symbol`.
Tests live in `tests/test_flightdyn.cpp` (GoogleTest) and `examples/validate.cpp`
(native asserts). Each test source comments the HLR id it covers.

## Physics conventions (fixed)
- Body axes **FRD** (X fwd / Y right / Z down); navigation frame **NED**.
- Euler **3-2-1** (yaw ψ → pitch θ → roll φ).
- `R_nb` maps **body → NED**; columns are the body axes projected into NED; identity at zero attitude.
- ISA constants: `P0=101325`, `T0=288.15`, `L=0.0065`, `R=287.0528`, `γ=1.4`, `g0=9.80665`.
  `RHO0 = P0/(R·T0)` is **derived**, never hard-coded. Troposphere formula + isothermal layer above 11 km.
- Compressibility: CAS from sea-level impact pressure `qc`; Mach from `qc` and local static pressure; `TAS = M·a_local`; `EAS = TAS·√σ` (exact). **Subsonic only (M < 1)**; M ≥ 1 is out of model.
- Wind: **FROM** bearing convention, horizontal wind only. AoA = sideslip = 0 ⇒ velocity vector along the nose, `FPA = pitch`, GS = horizontal ground speed magnitude.

## Traceability matrix

| HLR | Requirement | Function | Test |
|-----|-------------|----------|------|
| HLR-UNIT-001 | Knots/Feet/Radians/Degrees/Celsius are distinct types; mixing is a compile error | `units.hpp :: Quantity<Tag>` | `Units.LiteralsAndConversions` |
| HLR-UNIT-002 | UDL literals `_kt _ft _deg _rad _degC` | `units.hpp :: literals::operator""_*` | `Units.LiteralsAndConversions` |
| HLR-UNIT-003 | Explicit conversions between comparable units (ft↔m, kt↔m/s, deg↔rad, °C↔K) | `units.hpp :: to_meters/to_si/to_radians/to_kelvin/…` | `Units.LiteralsAndConversions` |
| HLR-UNIT-004 | constexpr-friendly, no heap, no exceptions | `units.hpp` (all `constexpr noexcept`) | compile-time (header) |
| HLR-UNIT-005 | Vec3 in NED with dot/cross/norm | `units.hpp :: Vec3` | `Units.Vec3Algebra` |
| HLR-ATM-001 | Sea-level ISA: T=288.15 K, p=101325 Pa, σ=1 | `atmosphere.hpp :: isa::atmosphere` | `Atmosphere.SeaLevelStandard`, `validate` |
| HLR-ATM-002 | RHO0 derived from P0/(R·T0) | `atmosphere.hpp :: isa::RHO0` | `Atmosphere.Rho0IsDerived` |
| HLR-ATM-003 | Troposphere + isothermal layer, continuous at 11 km (216.65 K) | `atmosphere.hpp :: isa_temperature_k/isa_pressure_pa` | `Atmosphere.TropopauseContinuity` |
| HLR-ATM-004 | ISA deviation ΔT shifts temperature/density, not pressure | `atmosphere.hpp :: isa::atmosphere(.,ΔT)` | `Atmosphere.IsaDeviationShiftsDensityNotPressure` |
| HLR-ATM-005 | Density altitude = 0 at SL standard | `atmosphere.hpp :: isa::density_altitude` | `Atmosphere.DensityAltitudeSeaLevel`, `validate` |
| HLR-ATM-006 | Hot day ⇒ density altitude above pressure altitude | `atmosphere.hpp :: isa::density_altitude` | `Atmosphere.DensityAltitudeAboveOnHotDay` |
| HLR-SPD-001 | At SL ISA: TAS = EAS = CAS, compressibility correction 0 | `airspeed.hpp :: airspeed::solve` | `Airspeed.SeaLevelTasEqualsCas`, `validate` |
| HLR-SPD-002 | FL350/ISA/CAS272 ⇒ M≈0.80, TAS≈461 kt | `airspeed.hpp :: airspeed::solve` | `Airspeed.FL350Reference`, `validate` |
| HLR-SPD-003 | Compressibility correction (CAS−EAS) 12–18 kt at FL350 | `airspeed.hpp :: airspeed::solve` | `Airspeed.FL350Reference`, `validate` |
| HLR-SPD-004 | EAS temperature-independent; hot TAS > cold TAS | `airspeed.hpp :: airspeed::solve` | `Airspeed.EasTemperatureIndependent`, `validate` |
| HLR-SPD-005 | Subsonic only (M<1); M≥1 out of model | `airspeed.hpp` (documented) | n/a (documented limit) |
| HLR-ATT-001 | Zero-attitude DCM is identity | `attitude.hpp :: dcm_body_to_ned` | `Attitude.ZeroAttitudeIdentity`, `validate` |
| HLR-ATT-002 | DCM orthonormal (RᵀR = I) | `attitude.hpp :: dcm_body_to_ned` | `Attitude.DcmOrthonormal` |
| HLR-ATT-003 | Quaternion unit norm for arbitrary attitude | `attitude.hpp :: quaternion_from_euler` | `Attitude.QuaternionUnitNorm`, `validate` |
| HLR-ATT-004 | DCM columns = body axes in NED (nose projection) | `attitude.hpp :: dcm_body_to_ned` | `Attitude.NoseProjection` |
| HLR-NAV-001 | Pure head/tailwind ⇒ GS = TAS ∓ wind | `navigation.hpp :: nav::wind_triangle` | `Navigation.PureHeadwind/PureTailwind`, `validate` |
| HLR-NAV-002 | Left wind ⇒ right (positive) drift | `navigation.hpp :: nav::wind_triangle` | `Navigation.LeftWindRightDrift`, `validate` |
| HLR-NAV-003 | Vertical speed = TAS·sin(FPA), + climb | `navigation.hpp :: nav::wind_triangle` | `Navigation.ClimbVerticalSpeed`, `validate` |
| HLR-NAV-004 | FPA = pitch (AoA/sideslip 0) | `navigation.hpp :: nav::wind_triangle` | `Navigation.ClimbVerticalSpeed`, `validate` |
| HLR-NAV-005 | Headwind component (+head / −tail) | `navigation.hpp :: nav::wind_triangle` | `Navigation.PureHeadwind/PureTailwind` |
| HLR-NAV-006 | Crosswind component (+ from the right) | `navigation.hpp :: nav::wind_triangle` | `Navigation.LeftWindRightDrift` |
| HLR-SOL-001 | Single `solve()` entry, all-double in/out | `solver.hpp :: fd::solve` | `Solver.EndToEndFL350` |
| HLR-SOL-002 | End-to-end consistency (atmosphere→airspeed→nav→attitude) | `solver.hpp :: fd::solve` | `Solver.EndToEndFL350` |
| HLR-SOL-003 | Flattened DCM (row-major) + quaternion in outputs | `solver.hpp :: fd::solve` | `Solver.ZeroAttitudeDcmIdentityFlattened` |

## Reference values (asserted)
- SL ISA: T 288.15 K, p 101325 Pa, σ 1.0, TAS == CAS, compressibility correction 0.
- FL350 / ISA / CAS 272 → M ≈ 0.80, TAS ≈ 461 kt, compressibility correction 12–18 kt.
- 8° climb / TAS ≈ 254 → VS ≈ +3580 fpm, FPA = 8°.
- hot(+20 °C) TAS > cold(−20 °C) TAS; EAS temperature-independent.
- zero-attitude DCM identity; arbitrary attitude quaternion unit norm.
- pure headwind ⇒ GS = TAS − wind; left wind ⇒ right (positive) drift.
