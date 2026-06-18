import createFlightDyn from './flightdyn.js';

const loadingEl = document.getElementById('loading');

let M = null;          // the WASM module
let ready = false;     // gate: block solve() until true

async function init() {
  M = await createFlightDyn();
  ready = true;
  loadingEl.style.display = 'none';
  console.log('ready');
  // Later tasks: build scene + first render here.
}

init().catch(err => {
  loadingEl.textContent = 'WASM LOAD FAILED';
  console.error(err);
});
