# flightdyn

Header-only C++17 flight-dynamics core: strongly-typed units, ISA standard
atmosphere, subsonic compressible airspeed chain, attitude (Euler 3-2-1 → DCM →
quaternion), and the wind triangle — plus a WebAssembly module and a
dependency-free native console example.

- **Header-only, zero dependencies, no heap, no exceptions, constexpr-friendly.**
  Portable to bare metal (e.g. STM32).
- **Strongly-typed units.** `Knots`, `Feet`, `Radians`, `Degrees`, `Celsius` are
  distinct types; putting a `Knots` where a `Feet` is expected fails to compile.
  UDLs: `220.0_kt`, `35000.0_ft`, `8.0_deg`.
- **Requirements-first.** Every behavior is specified in
  [REQUIREMENTS.md](REQUIREMENTS.md) (HLR-xxx) and traced to a function and a test.

> Scope: pure library + WASM module + console example. three.js / UI integration
> is out of scope.

## Layout

```
include/flightdyn/
  units.hpp        strong-typed units + Vec3 (NED)
  atmosphere.hpp   ISA (troposphere + isothermal layer), ΔT deviation, density / a / density altitude
  airspeed.hpp     subsonic compressible CAS→EAS→TAS, Mach, compressibility correction
  attitude.hpp     Euler 3-2-1 → body↔NED DCM → quaternion
  navigation.hpp   wind triangle: GS, track, drift, VS, FPA, head/cross wind
  solver.hpp       FlightInputs/FlightOutputs (all double) + solve()
bindings/flightdyn_bind.cpp   embind wrapper exposing solve() (ES6 module)
examples/validate.cpp         dependency-free native validation (asserts)
tests/test_flightdyn.cpp      GoogleTest, each test tagged with its HLR
CMakeLists.txt                interface lib + validate + FetchContent(googletest) + ctest
build_wasm.sh                 emcc build script
.github/workflows/ci.yml      native build + validate + ctest
```

## Conventions

- Body axes **FRD** (X fwd / Y right / Z down); navigation **NED**. Euler **3-2-1**.
- `R_nb` maps body → NED; columns are the body axes in NED; identity at zero attitude.
- ISA: `P0=101325`, `T0=288.15`, `L=0.0065`, `R=287.0528`, `γ=1.4`, `g0=9.80665`;
  `RHO0 = P0/(R·T0)` derived. Troposphere + isothermal layer above 11 km.
- Airspeed is **subsonic only (M < 1)**. EAS = TAS·√σ (exact). ΔT shifts
  temperature/density at a fixed pressure altitude (pressure unchanged).
- Wind uses the **FROM** bearing convention, horizontal only. AoA = sideslip = 0 ⇒
  velocity along the nose, FPA = pitch.

## Build & test

Native validation (warnings-clean, no dependencies):

```sh
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -Iinclude examples/validate.cpp -o build/validate
./build/validate          # -> "0 failures"
```

Full suite via CMake + GoogleTest (downloaded with FetchContent):

```sh
cmake -S . -B build-cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-cmake -j
ctest --test-dir build-cmake --output-on-failure   # -> 21/21 pass
```

## WebAssembly

Requires the Emscripten SDK active in your shell:

```sh
git clone https://github.com/emscripten-core/emsdk && cd emsdk
./emsdk install latest && ./emsdk activate latest && source ./emsdk_env.sh
cd /path/to/flightdyn && ./build_wasm.sh        # -> web/flightdyn.js + web/flightdyn.wasm
```

Use from JavaScript (ES6 module):

```js
import Module from './web/flightdyn.js';
const fd = await Module();
const out = fd.solve({
  pressure_altitude_ft: 35000, cas_kt: 272, delta_isa_c: 0,
  heading_deg: 90, roll_deg: 0, pitch_deg: 2,
  wind_from_deg: 270, wind_speed_kt: 50,
});
console.log(out.mach, out.tas_kt, out.ground_speed_kt);
```

> The embind value-objects expose the scalar outputs, including the attitude
> quaternion as `qw`/`qx`/`qy`/`qz` (embind can't bind raw arrays). The flattened
> DCM (`dcm[9]`) and the `quat[4]` array form remain native C++ only.

## 3D viewer (local)

The `web/` folder ships a standalone three.js viewer that consumes the WASM
`solve()`. It must be served over HTTP (WASM fetch fails under `file://`):

```sh
cd web
python3 -m http.server 8000
# open http://localhost:8000/
```

Physics is entirely WASM; the page only collects slider input and renders.

## Library use

```cpp
#include "flightdyn/solver.hpp"
using namespace fd;
using namespace fd::literals;

FlightInputs in;
in.pressure_altitude_ft = 35000;
in.cas_kt = 272;
FlightOutputs out = solve(in);   // out.mach ≈ 0.80, out.tas_kt ≈ 461
```

Individual modules are usable standalone, e.g. `airspeed::solve(272.0_kt,
isa::atmosphere(35000.0_ft))` or `attitude::dcm_body_to_ned(roll, pitch, yaw)`.
