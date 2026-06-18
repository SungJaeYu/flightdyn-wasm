import createFlightDyn from './flightdyn.js';
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const C = { cyan:0x3FC8D4, amber:0xF0A93B, gs:0x52e08a, roll:0xff5c6a, pitch:0x52e08a, yaw:0x5aa9ff, dim:0x7e949b };
let renderer, scene, camera, controls, aircraft, qMap;
let vecTAS, vecW, vecGS;   // ArrowHelpers, rebuilt each update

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

// Fixed NED->viewer-basis map: N->+X, E->+Z, D->-Y.
function makeQMap() {
  const m = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(1, 0, 0),   // N
    new THREE.Vector3(0, 0, 1),   // E
    new THREE.Vector3(0, -1, 0),  // D
  );
  return new THREE.Quaternion().setFromRotationMatrix(m);
}

function axis(dir, color, len = 2.4) {
  return new THREE.ArrowHelper(dir.clone().normalize(), new THREE.Vector3(), len, color, 0.4, 0.22);
}

function buildScene() {
  const stage = document.getElementById('stage');
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  renderer.setClearColor(0x0B0F12, 1);
  stage.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(50, stage.clientWidth / stage.clientHeight, 0.1, 100);
  camera.position.set(6, 4, 6);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;

  scene.add(new THREE.AmbientLight(0xffffff, 0.7));
  const dir = new THREE.DirectionalLight(0xffffff, 0.8); dir.position.set(5, 10, 7); scene.add(dir);

  qMap = makeQMap();

  // World NED frame (fixed): N amber(+X), E cyan(+Z), D grey(-Y).
  scene.add(axis(new THREE.Vector3(1, 0, 0), C.amber, 3));
  scene.add(axis(new THREE.Vector3(0, 0, 1), C.cyan, 3));
  scene.add(axis(new THREE.Vector3(0, -1, 0), C.dim, 3));

  // Aircraft = low-poly jet (cone nose +Xb) + body-axis triad as children.
  aircraft = new THREE.Group();
  const body = new THREE.Mesh(
    new THREE.ConeGeometry(0.35, 1.6, 12).rotateZ(-Math.PI / 2),
    new THREE.MeshStandardMaterial({ color: 0xcfe3e7, metalness: 0.2, roughness: 0.6 }),
  );
  const wing = new THREE.Mesh(
    new THREE.BoxGeometry(0.5, 0.06, 2.2),
    new THREE.MeshStandardMaterial({ color: 0x9fb6bd }),
  );
  aircraft.add(body, wing);
  // Body axes FRD: Xb fwd red, Yb right green, Zb down blue (in viewer basis via parent rotation).
  aircraft.add(axis(new THREE.Vector3(1, 0, 0), C.roll));   // Xb
  aircraft.add(axis(new THREE.Vector3(0, 0, 1), C.pitch));  // Yb (right = +E = +Z viewer)
  aircraft.add(axis(new THREE.Vector3(0, -1, 0), C.yaw));   // Zb (down = +D = -Y viewer)
  scene.add(aircraft);

  window.addEventListener('resize', onResize);
  renderLoop();
}

function onResize() {
  const stage = document.getElementById('stage');
  if (!renderer) return;
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  camera.aspect = stage.clientWidth / stage.clientHeight;
  camera.updateProjectionMatrix();
}

// rAF: render only — NEVER solve here.
function renderLoop() {
  requestAnimationFrame(renderLoop);
  if (controls) controls.update();
  if (renderer) renderer.render(scene, camera);
}

// NED unit vector for a compass bearing (deg) in viewer basis (horizontal plane).
function bearingVec(deg) {
  const r = deg * Math.PI / 180;
  // N=+X, E=+Z: x=cos(b), z=sin(b)
  return new THREE.Vector3(Math.cos(r), 0, Math.sin(r));
}

function setArrow(prev, dir, color, len) {
  if (prev) scene.remove(prev);
  const a = new THREE.ArrowHelper(dir.clone().normalize(), new THREE.Vector3(), Math.max(len, 0.001), color, 0.45, 0.25);
  scene.add(a);
  return a;
}

function updateScene(o) {
  if (!aircraft) return;
  // Attitude: NED quaternion -> viewer basis via qMap conjugation.
  const qNED = new THREE.Quaternion(o.qx, o.qy, o.qz, o.qw); // three: (x,y,z,w)
  aircraft.quaternion.copy(qMap).multiply(qNED).multiply(qMap.clone().invert());

  // Velocity vectors scaled to a readable range (knots/120).
  const S = 1 / 120;
  // TAS along nose (body +Xb after attitude); tilt by FPA in vertical plane along heading.
  const fpa = o.fpa_deg * Math.PI / 180;
  const hdg = bearingVec(state.heading_deg);
  const tasDir = new THREE.Vector3(hdg.x * Math.cos(fpa), -Math.sin(fpa), hdg.z * Math.cos(fpa)); // up = -Y
  vecTAS = setArrow(vecTAS, tasDir, C.cyan, o.tas_kt * S);
  // Wind: horizontal, blowing TO (from + 180). wind_speed_kt is a solve INPUT,
  // not an output field — read it from state; setArrow guards the zero case.
  const windTo = bearingVec((state.wind_from_deg + 180) % 360);
  vecW = setArrow(vecW, windTo, C.amber, state.wind_speed_kt * S);
  // GS: horizontal along track.
  vecGS = setArrow(vecGS, bearingVec(o.track_deg), C.gs, o.ground_speed_kt * S);
}

const CONTROLS = [
  ['Attitude', [
    ['roll_deg', 'ROLL', -180, 180, 1], ['pitch_deg', 'PITCH', -90, 90, 1], ['heading_deg', 'YAW/HDG', 0, 359, 1],
  ]],
  ['Airspeed & Atmosphere', [
    ['cas_kt', 'CAS', 60, 400, 1], ['pressure_altitude_ft', 'ALT', 0, 45000, 100], ['delta_isa_c', 'ISA DEV', -30, 30, 1],
  ]],
  ['Wind', [
    ['wind_from_deg', 'WIND FROM', 0, 359, 1], ['wind_speed_kt', 'WIND SPEED', 0, 120, 1],
  ]],
];

function buildControls() {
  const root = document.getElementById('controls');
  root.innerHTML = CONTROLS.map(([title, items]) => `
    <div class="group"><h3>${title.toUpperCase()}</h3>
      ${items.map(([key, label, min, max, step]) => `
        <div class="ctl">
          <label>${label}<span id="v_${key}">${state[key]}</span></label>
          <input type="range" id="c_${key}" min="${min}" max="${max}" step="${step}" value="${state[key]}">
        </div>`).join('')}
    </div>`).join('');

  CONTROLS.flatMap(([, items]) => items).forEach(([key]) => {
    const input = document.getElementById('c_' + key);
    input.addEventListener('input', () => {
      state[key] = Number(input.value);
      document.getElementById('v_' + key).textContent = input.value;
      update();   // one solve per input event
    });
  });
}

// North-up 2D wind triangle: heading air vector + wind vector = ground vector.
function drawInset(o) {
  const cv = document.getElementById('inset');
  const ctx = cv.getContext('2d');
  const w = cv.width, h = cv.height, cx = w / 2, cy = h / 2;
  ctx.clearRect(0, 0, w, h);
  const maxKt = Math.max(o.tas_kt, o.ground_speed_kt, 1);
  const sc = (Math.min(w, h) * 0.42) / maxKt;
  // bearing(deg) -> screen vector (north up, east right, y down)
  const pt = (deg, kt) => {
    const r = (deg - 90) * Math.PI / 180; // 0deg = up
    return [cx + Math.cos(r) * kt * sc, cy + Math.sin(r) * kt * sc];
  };
  const line = (x0, y0, x1, y1, col) => {
    ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath();
    ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
  };
  // air vector (TAS along heading) from origin
  const [ax, ay] = pt(state.heading_deg, o.tas_kt);
  line(cx, cy, ax, ay, '#3FC8D4');
  // wind vector (blowing TO) appended at air-vector tip
  const wr = ((state.wind_from_deg + 180) % 360 - 90) * Math.PI / 180;
  const wx = ax + Math.cos(wr) * state.wind_speed_kt * sc;
  const wy = ay + Math.sin(wr) * state.wind_speed_kt * sc;
  line(ax, ay, wx, wy, '#F0A93B');
  // ground vector (origin -> track tip)
  const [gx, gy] = pt(o.track_deg, o.ground_speed_kt);
  line(cx, cy, gx, gy, '#52e08a');
  // N label
  ctx.fillStyle = '#7e949b'; ctx.font = '10px ui-monospace'; ctx.fillText('N', cx - 3, 12);
}

async function init() {
  M = await createFlightDyn();
  ready = true;
  loadingEl.style.display = 'none';
  console.log('ready');
  buildScene();
  buildControls();
  update();
}

// Single update path: solve once, then refresh all views.
function update() {
  const o = runSolve();
  if (!o) return;
  renderCards(o);
  updateScene(o);
  drawInset(o);
}

init().catch(err => {
  loadingEl.textContent = 'WASM LOAD FAILED';
  console.error(err);
});
