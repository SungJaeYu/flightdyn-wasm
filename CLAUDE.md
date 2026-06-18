# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Header-only C++17 flight-dynamics core (`namespace fd`): strongly-typed units, ISA
atmosphere, subsonic compressible airspeed, attitude, wind triangle — plus an
embind WASM module and a dependency-free native console example. No heap, no
exceptions in the core, constexpr-friendly, portable to bare metal (STM32).
Scope is library + WASM + console example only; three.js / UI is out of scope.

## Commands

```sh
# Native validation — warnings MUST be zero, output MUST be "0 failures"
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -Iinclude examples/validate.cpp -o build/validate
./build/validate

# Full GoogleTest suite (FetchContent downloads gtest; needs network on first run)
cmake -S . -B build-cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-cmake -j
ctest --test-dir build-cmake --output-on-failure

# Run a single test
ctest --test-dir build-cmake -R Airspeed.FL350Reference --output-on-failure
./build-cmake/test_flightdyn --gtest_filter='Navigation.*'

# WebAssembly (requires emsdk active in the shell; see build_wasm.sh header)
./build_wasm.sh        # -> web/flightdyn.js + web/flightdyn.wasm
```

Local note: `cmake`/`emcc` are not part of the base toolchain here — install via
`brew install cmake` and the emsdk respectively. CI (`.github/workflows/ci.yml`)
runs the native validate (with `-Werror`) and ctest on ubuntu.

## Architecture

The dependency chain is strict and one-directional; respect it when editing:

```
units.hpp → atmosphere.hpp → airspeed.hpp
units.hpp → attitude.hpp
units.hpp → navigation.hpp
            solver.hpp  (includes all of the above; single entry point)
```

- **`units.hpp`** — `Quantity<Tag>`, a `double` wrapped with a phantom tag. Same-tag
  arithmetic only, so `Knots`/`Feet`/etc. don't mix at compile time. Conversions are
  explicit free functions (`to_meters`, `to_si`, `to_radians`, …). SI internals
  (`Meters`/`Kelvin`/`Pascal`/`KgPerM3`/…) are *also* tagged so the core never
  confuses them. UDLs (`_kt _ft _deg _rad _degC`) live in `inline namespace literals`.
- **`solver.hpp`** is the seam between the strongly-typed core and the outside world:
  `FlightInputs`/`FlightOutputs` are **plain doubles** (stable ABI for bindings).
  `solve()` builds strong types from the doubles, runs the core, flattens back to
  doubles (incl. row-major `dcm[9]` and `quat[4]`).
- Bindings, tests, and `validate.cpp` all go through `solve()` or the per-module
  entry points (`isa::atmosphere`, `airspeed::solve`, `attitude::dcm_body_to_ned`,
  `nav::wind_triangle`).

## Non-obvious conventions (don't break these)

- **Frames:** body **FRD** (X fwd / Y right / Z down), navigation **NED**. Euler **3-2-1**
  (yaw→pitch→roll). `dcm_body_to_ned` returns `R_nb` (body→NED); its columns are the
  body axes in NED and it is identity at zero attitude.
- **ISA constants** live in `fd::isa` (`atmosphere.hpp`). `RHO0` is **derived** from
  `P0/(R*T0)` — never hard-code a density. Troposphere formula below 11 km, isothermal
  layer above. `TROPO_EXP = G0/(L*R)`.
- **ISA deviation (ΔT):** pressure is fixed by pressure altitude and is **unchanged** by
  ΔT; only temperature and density move. This is what makes "hot TAS > cold TAS, EAS
  temperature-independent" hold by construction — preserve it.
- **Airspeed is subsonic only (M < 1).** CAS is defined via sea-level impact pressure
  `qc`; Mach from `qc` and *local* static pressure; `EAS = TAS·√σ` (exact). M ≥ 1 is
  explicitly out of model.
- **Wind triangle** uses the **FROM** bearing convention, horizontal wind only, with
  AoA = sideslip = 0 (velocity along the nose, `FPA = pitch`). Sign conventions:
  drift + = right, crosswind + = from the right, headwind + = headwind. The
  `validate.cpp` / `Navigation.*` tests pin these signs.
- **embind limitation:** value-objects can't bind raw C arrays, so the WASM `solve()`
  exposes scalar outputs only; `dcm[9]`/`quat[4]` are native-C++ only.

## Requirements-first workflow

Every behavior is specified in `REQUIREMENTS.md` as `HLR-xxx`, implemented by a named
function, and traced to a test. When adding or changing behavior: update the HLR matrix,
tag the new test with its HLR id (see existing `// HLR-...` comments in
`tests/test_flightdyn.cpp`), and keep the reference values in `validate.cpp` and
`REQUIREMENTS.md` in sync. The asserted reference values (SL ISA, FL350/CAS272 → M≈0.80
TAS≈461kt, 8° climb → +3580 fpm, etc.) are the ground truth — if code disagrees with
them, the code is wrong.
