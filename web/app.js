import createFlightDyn from './flightdyn.js';

const loadingEl = document.getElementById('loading');

let M = null;          // the WASM module
let ready = false;     // gate: block solve() until true

const state = {
  pressure_altitude_ft: 35000, cas_kt: 272, delta_isa_c: 0,
  heading_deg: 90, roll_deg: 0, pitch_deg: 2,
  wind_from_deg: 270, wind_speed_kt: 50,
};

function runSolve() {
  if (!ready) return null;            // gate
  return M.solve(state);              // one solve per call; never in rAF
}

const fmt = (v, d = 1) => Number(v).toFixed(d);

function renderCards(o) {
  const cards = document.getElementById('cards');
  const supersonic = o.mach >= 1;
  cards.innerHTML = `
    <div class="card"><h3>ATMOSPHERE</h3>
      ${row('TEMP', fmt(o.temperature_c) + ' °C')}
      ${row('PRESS', fmt(o.pressure_pa, 0) + ' Pa')}
      ${row('DENSITY', fmt(o.density_kgm3, 3) + ' kg/m³')}
      ${row('DENS ALT', fmt(o.density_altitude_ft, 0) + ' ft')}
      ${row('SOUND', fmt(o.speed_of_sound_kt) + ' kt')}
      ${row('SIGMA', fmt(o.sigma, 3))}
    </div>
    <div class="card"><h3>SPEEDS</h3>
      ${row('CAS', fmt(state.cas_kt) + ' kt')}
      ${row('EAS', fmt(o.eas_kt) + ' kt')}
      ${row('TAS', fmt(o.tas_kt) + ' kt')}
      ${row('MACH', fmt(o.mach, 3), supersonic ? '⚠' : '')}
      ${row('COMP CORR', fmt(o.compressibility_correction_kt) + ' kt')}
    </div>
    <div class="card"><h3>FLIGHT PATH</h3>
      ${row('GS', fmt(o.ground_speed_kt) + ' kt')}
      ${row('TRACK', fmt(o.track_deg) + ' °')}
      ${row('DRIFT', fmt(o.drift_deg) + ' °')}
      ${row('VS', fmt(o.vertical_speed_fpm, 0) + ' fpm')}
      ${row('FPA', fmt(o.fpa_deg) + ' °')}
      ${row('HEADWIND', fmt(o.headwind_kt) + ' kt')}
      ${row('CROSSWIND', fmt(o.crosswind_kt) + ' kt')}
    </div>`;
}

function row(k, v, badge = '') {
  return `<div class="row${badge ? ' warn' : ''}"><span class="k">${k}</span><span>${v} ${badge}</span></div>`;
}

async function init() {
  M = await createFlightDyn();
  ready = true;
  loadingEl.style.display = 'none';
  console.log('ready');
  update();
}

// Single update path: solve once, then refresh all views.
function update() {
  const o = runSolve();
  if (!o) return;
  renderCards(o);
  // Later tasks: updateScene(o), updateInset(o).
}

init().catch(err => {
  loadingEl.textContent = 'WASM LOAD FAILED';
  console.error(err);
});
