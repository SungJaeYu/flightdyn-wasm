// bindings/flightdyn_bind.cpp
// Emscripten/embind wrapper exposing fd::solve() to JavaScript as an ES6 module.
// Built by build_wasm.sh into web/flightdyn.js + web/flightdyn.wasm.
//
// Usage (JS):
//   import Module from './flightdyn.js';
//   const fd = await Module();
//   const out = fd.solve({ pressure_altitude_ft: 35000, cas_kt: 272, ... });
#include "flightdyn/solver.hpp"

#include <emscripten/bind.h>

using namespace emscripten;

EMSCRIPTEN_BINDINGS(flightdyn) {
    value_object<fd::FlightInputs>("FlightInputs")
        .field("pressure_altitude_ft", &fd::FlightInputs::pressure_altitude_ft)
        .field("cas_kt",               &fd::FlightInputs::cas_kt)
        .field("delta_isa_c",          &fd::FlightInputs::delta_isa_c)
        .field("heading_deg",          &fd::FlightInputs::heading_deg)
        .field("roll_deg",             &fd::FlightInputs::roll_deg)
        .field("pitch_deg",            &fd::FlightInputs::pitch_deg)
        .field("wind_from_deg",        &fd::FlightInputs::wind_from_deg)
        .field("wind_speed_kt",        &fd::FlightInputs::wind_speed_kt);

    value_object<fd::FlightOutputs>("FlightOutputs")
        .field("temperature_c",                 &fd::FlightOutputs::temperature_c)
        .field("pressure_pa",                   &fd::FlightOutputs::pressure_pa)
        .field("density_kgm3",                  &fd::FlightOutputs::density_kgm3)
        .field("density_altitude_ft",           &fd::FlightOutputs::density_altitude_ft)
        .field("speed_of_sound_kt",             &fd::FlightOutputs::speed_of_sound_kt)
        .field("sigma",                         &fd::FlightOutputs::sigma)
        .field("mach",                          &fd::FlightOutputs::mach)
        .field("tas_kt",                        &fd::FlightOutputs::tas_kt)
        .field("eas_kt",                        &fd::FlightOutputs::eas_kt)
        .field("compressibility_correction_kt", &fd::FlightOutputs::compressibility_correction_kt)
        .field("ground_speed_kt",               &fd::FlightOutputs::ground_speed_kt)
        .field("track_deg",                     &fd::FlightOutputs::track_deg)
        .field("drift_deg",                     &fd::FlightOutputs::drift_deg)
        .field("vertical_speed_fpm",            &fd::FlightOutputs::vertical_speed_fpm)
        .field("fpa_deg",                       &fd::FlightOutputs::fpa_deg)
        .field("headwind_kt",                   &fd::FlightOutputs::headwind_kt)
        .field("crosswind_kt",                  &fd::FlightOutputs::crosswind_kt)
        .field("qw", &fd::FlightOutputs::qw)
        .field("qx", &fd::FlightOutputs::qx)
        .field("qy", &fd::FlightOutputs::qy)
        .field("qz", &fd::FlightOutputs::qz);

    function("solve", &fd::solve);
}
