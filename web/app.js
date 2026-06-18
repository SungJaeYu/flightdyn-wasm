import createFlightDyn from "./flightdyn.js";
import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";

const C = {
  cyan: 0x3fc8d4,
  amber: 0xf0a93b,
  gs: 0x52e08a,
  roll: 0xff5c6a,
  pitch: 0x2ecc71,
  yaw: 0x5aa9ff,
  dim: 0x7e949b,
};
let renderer, scene, camera, controls, aircraft, qMap;
let vecTAS, vecW, vecGS;
let lblTAS, lblW, lblGS;

const loadingEl = document.getElementById("loading");

let M = null;
let ready = false;

const state = {
  pressure_altitude_ft: 35000,
  cas_kt: 272,
  delta_isa_c: 0,
  heading_deg: 90,
  roll_deg: 0,
  pitch_deg: 2,
  wind_from_deg: 270,
  wind_speed_kt: 50,
};

function runSolve() {
  if (!ready) return null;
  return M.solve(state);
}

const fmt = (v, d = 1) => Number(v).toFixed(d);

function renderCards(o) {
  const cards = document.getElementById("cards");
  const supersonic = o.mach >= 1;
  cards.innerHTML = `
    <div class="card"><h3>ATMOSPHERE</h3>
      ${row("TEMP", fmt(o.temperature_c) + " °C")}
      ${row("PRESS", fmt(o.pressure_pa, 0) + " Pa")}
      ${row("DENSITY", fmt(o.density_kgm3, 3) + " kg/m³")}
      ${row("DENS ALT", fmt(o.density_altitude_ft, 0) + " ft")}
      ${row("SOUND", fmt(o.speed_of_sound_kt) + " kt")}
      ${row("SIGMA", fmt(o.sigma, 3))}
    </div>
    <div class="card"><h3>SPEEDS</h3>
      ${row("CAS", fmt(state.cas_kt) + " kt")}
      ${row("EAS", fmt(o.eas_kt) + " kt")}
      ${row("TAS", fmt(o.tas_kt) + " kt")}
      ${row("MACH", fmt(o.mach, 3), supersonic ? "⚠" : "")}
      ${row("COMP CORR", fmt(o.compressibility_correction_kt) + " kt")}
    </div>
    <div class="card"><h3>FLIGHT PATH</h3>
      ${row("GS", fmt(o.ground_speed_kt) + " kt")}
      ${row("TRACK", fmt(o.track_deg) + " °")}
      ${row("DRIFT", fmt(o.drift_deg) + " °")}
      ${row("VS", fmt(o.vertical_speed_fpm, 0) + " fpm")}
      ${row("FPA", fmt(o.fpa_deg) + " °")}
      ${row("HEADWIND", fmt(o.headwind_kt) + " kt")}
      ${row("CROSSWIND", fmt(o.crosswind_kt) + " kt")}
    </div>`;
}

function row(k, v, badge = "") {
  return `<div class="row${badge ? " warn" : ""}"><span class="k">${k}</span><span>${v} ${badge}</span></div>`;
}

function makeQMap() {
  const m = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(0, -1, 0),
  );
  return new THREE.Quaternion().setFromRotationMatrix(m);
}

function axis(dir, color, len = 2.4) {
  return new THREE.ArrowHelper(
    dir.clone().normalize(),
    new THREE.Vector3(),
    len,
    color,
    0.4,
    0.22,
  );
}

function makeTextSprite(message, colorStr) {
  const canvas = document.createElement("canvas");
  const size = 128;
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");

  ctx.font = "Bold 36px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillStyle = colorStr;
  ctx.fillText(message, size / 2, size / 2);

  const texture = new THREE.CanvasTexture(canvas);
  const material = new THREE.SpriteMaterial({
    map: texture,
    transparent: true,
  });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(0.7, 0.7, 1);
  return sprite;
}

// A tapered, swept lifting surface (wing / stabilizer / fin), built in the
// model frame: +x forward, +z right (span), +y up. Returns a right-side
// half-surface rooted at the centerline and extending toward +z.
function makeSurface(rootChord, tipChord, span, sweep, thickness, material) {
  const shape = new THREE.Shape();
  shape.moveTo(rootChord / 2, 0); // root leading edge
  shape.lineTo(rootChord / 2 - sweep, span); // tip leading edge
  shape.lineTo(rootChord / 2 - sweep - tipChord, span); // tip trailing edge
  shape.lineTo(-rootChord / 2, 0); // root trailing edge
  shape.lineTo(rootChord / 2, 0);
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: thickness,
    bevelEnabled: false,
    steps: 1,
  });
  geo.translate(0, 0, -thickness / 2); // center thickness on the plane
  geo.rotateX(Math.PI / 2); // span -> +z, thickness -> y
  return new THREE.Mesh(geo, material);
}

// Stylized airliner in the model frame (+x nose, +z right wing, +y up).
function makeAircraft() {
  const g = new THREE.Group();
  // Scale the model up a touch; axes/labels added by the caller stay 1:1.
  const model = new THREE.Group();
  model.scale.setScalar(1.25);
  g.add(model);
  const skin = new THREE.MeshStandardMaterial({
    color: 0xdfe9ec,
    metalness: 0.45,
    roughness: 0.4,
  });
  const panel = new THREE.MeshStandardMaterial({
    color: 0x9fb6bd,
    metalness: 0.35,
    roughness: 0.5,
    side: THREE.DoubleSide,
  });
  const accent = new THREE.MeshStandardMaterial({
    color: 0x3fc8d4,
    metalness: 0.3,
    roughness: 0.45,
  });
  const dark = new THREE.MeshStandardMaterial({
    color: 0x2a3338,
    metalness: 0.2,
    roughness: 0.7,
  });

  // Fuselage: capsule along x, with a pointed nose cone.
  const fuse = new THREE.Mesh(new THREE.CapsuleGeometry(0.17, 1.7, 8, 18), skin);
  fuse.rotation.z = Math.PI / 2;
  model.add(fuse);

  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.17, 0.5, 18), skin);
  nose.rotation.z = -Math.PI / 2;
  nose.position.x = 1.2;
  model.add(nose);

  // Cyan cheatline along the fuselage side for a bit of styling.
  const stripe = new THREE.Mesh(new THREE.BoxGeometry(1.9, 0.05, 0.02), accent);
  stripe.position.set(0.05, 0.04, 0.17);
  const stripe2 = stripe.clone();
  stripe2.position.z = -0.17;
  model.add(stripe, stripe2);

  // Main wings: swept, tapered, with a little dihedral.
  const dihedral = 0.1;
  const wR = makeSurface(0.62, 0.24, 1.15, 0.55, 0.045, panel);
  wR.position.x = 0.05;
  wR.rotation.x = -dihedral; // lift the +z (right) tip
  const wL = makeSurface(0.62, 0.24, 1.15, 0.55, 0.045, panel);
  wL.position.x = 0.05;
  wL.scale.z = -1;
  wL.rotation.x = dihedral;
  model.add(wR, wL);

  // Horizontal stabilizer (tail).
  const hR = makeSurface(0.34, 0.14, 0.5, 0.28, 0.035, panel);
  hR.position.x = -0.82;
  const hL = hR.clone();
  hL.scale.z = -1;
  model.add(hR, hL);

  // Vertical fin: a half-surface stood up onto +y.
  const fin = makeSurface(0.46, 0.18, 0.58, 0.42, 0.04, panel);
  fin.position.x = -0.78;
  fin.rotation.x = -Math.PI / 2; // span +z -> +y (up)
  model.add(fin);

  // Underwing engine nacelles.
  for (const z of [0.62, -0.62]) {
    const nacelle = new THREE.Mesh(
      new THREE.CylinderGeometry(0.1, 0.1, 0.42, 16),
      skin,
    );
    nacelle.rotation.z = Math.PI / 2;
    nacelle.position.set(0.12, -0.14, z);
    const intake = new THREE.Mesh(
      new THREE.CylinderGeometry(0.1, 0.1, 0.04, 16),
      dark,
    );
    intake.rotation.z = Math.PI / 2;
    intake.position.set(0.33, -0.14, z);
    model.add(nacelle, intake);
  }

  return g;
}

function buildScene() {
  const stage = document.getElementById("stage");
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  renderer.setClearColor(0x0b0f12, 1);
  stage.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(
    50,
    stage.clientWidth / stage.clientHeight,
    0.1,
    100,
  );

  // Pulled back so the velocity vectors don't appear to jut toward the lens.
  camera.position.set(8, 5, 8);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0, 0); // pivot on the aircraft (sits at the origin)
  controls.enableDamping = true;

  scene.add(new THREE.AmbientLight(0xffffff, 0.7));
  const dir = new THREE.DirectionalLight(0xffffff, 0.8);
  dir.position.set(5, 10, 7);
  scene.add(dir);

  qMap = makeQMap();

  // Single North reference axis for orientation.
  scene.add(axis(new THREE.Vector3(1, 0, 0), 0xffffff, 3));
  const lblN = makeTextSprite("N", "#ffffff");
  lblN.position.set(3.4, 0, 0);
  scene.add(lblN);

  aircraft = makeAircraft();

  aircraft.add(axis(new THREE.Vector3(1, 0, 0), C.roll));
  aircraft.add(axis(new THREE.Vector3(0, 0, 1), C.pitch));
  aircraft.add(axis(new THREE.Vector3(0, -1, 0), C.yaw));

  const lblXb = makeTextSprite("Xb", "#ff5c6a");
  lblXb.position.set(2.6, 0, 0);
  const lblYb = makeTextSprite("Yb", "#2ecc71");
  lblYb.position.set(0, 0, 2.6);
  const lblZb = makeTextSprite("Zb", "#5aa9ff");
  lblZb.position.set(0, -2.6, 0);
  aircraft.add(lblXb, lblYb, lblZb);

  scene.add(aircraft);

  lblTAS = makeTextSprite("TAS", "#3FC8D4");
  lblW = makeTextSprite("WIND", "#F0A93B");
  lblGS = makeTextSprite("GS", "#52e08a");
  scene.add(lblTAS, lblW, lblGS);
  window.addEventListener("resize", onResize);
  renderLoop();
}

function onResize() {
  const stage = document.getElementById("stage");
  if (!renderer) return;
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  camera.aspect = stage.clientWidth / stage.clientHeight;
  camera.updateProjectionMatrix();
}

function renderLoop() {
  requestAnimationFrame(renderLoop);
  if (controls) controls.update();
  if (renderer) renderer.render(scene, camera);
}

function bearingVec(deg) {
  const r = (deg * Math.PI) / 180;
  return new THREE.Vector3(Math.cos(r), 0, Math.sin(r));
}

function setArrow(prev, origin, dir, color, len) {
  if (prev) scene.remove(prev);
  const a = new THREE.ArrowHelper(
    dir.clone().normalize(),
    origin,
    Math.max(len, 0.001),
    color,
    0.45,
    0.25,
  );
  scene.add(a);
  return a;
}

function updateScene(o) {
  if (!aircraft) return;
  const qNED = new THREE.Quaternion(o.qx, o.qy, o.qz, o.qw);
  aircraft.quaternion.copy(qMap).multiply(qNED).multiply(qMap.clone().invert());

  // Knots -> scene units.
  const S = 1 / 200;
  const fpa = (o.fpa_deg * Math.PI) / 180;
  const hdg = bearingVec(state.heading_deg);

  // Shared origin for the wind-triangle vectors, below the aircraft.
  const triangleOrigin = new THREE.Vector3(0, -1.0, 0);

  const tasVec = new THREE.Vector3(
    hdg.x * Math.cos(fpa),
    Math.sin(fpa),
    hdg.z * Math.cos(fpa),
  ).multiplyScalar(o.tas_kt * S);

  const windTo = bearingVec((state.wind_from_deg + 180) % 360);
  const wVec = windTo.clone().multiplyScalar(state.wind_speed_kt * S);

  const gsVec = new THREE.Vector3().addVectors(tasVec, wVec);

  vecTAS = setArrow(
    vecTAS,
    triangleOrigin,
    tasVec.clone().normalize(),
    C.cyan,
    tasVec.length(),
  );
  vecW = setArrow(
    vecW,
    triangleOrigin.clone().add(tasVec),
    windTo,
    C.amber,
    wVec.length(),
  );

  const gsLen = gsVec.length();
  const gsDir =
    gsLen > 0.001 ? gsVec.clone().normalize() : new THREE.Vector3(1, 0, 0);

  vecGS = setArrow(vecGS, triangleOrigin, gsDir, C.gs, gsLen);

  lblTAS.position
    .copy(triangleOrigin)
    .addScaledVector(tasVec, 0.5)
    .add(new THREE.Vector3(0, 0.25, 0));

  if (state.wind_speed_kt < 2) {
    lblW.visible = false;
  } else {
    lblW.visible = true;
    lblW.position
      .copy(triangleOrigin)
      .add(tasVec)
      .addScaledVector(wVec, 0.5)
      .add(new THREE.Vector3(0, 0.25, 0));
  }

  lblGS.position
    .copy(triangleOrigin)
    .addScaledVector(gsVec, 0.5)
    .add(new THREE.Vector3(0, -0.3, 0));
}

const CONTROLS = [
  [
    "Attitude",
    [
      ["roll_deg", "ROLL", -180, 180, 1],
      ["pitch_deg", "PITCH", -90, 90, 1],
      ["heading_deg", "YAW/HDG", 0, 359, 1],
    ],
  ],
  [
    "Airspeed & Atmosphere",
    [
      ["cas_kt", "CAS", 60, 400, 1],
      ["pressure_altitude_ft", "ALT", 0, 45000, 100],
      ["delta_isa_c", "ISA DEV", -30, 30, 1],
    ],
  ],
  [
    "Wind",
    [
      ["wind_from_deg", "WIND FROM", 0, 359, 1],
      ["wind_speed_kt", "WIND SPEED", 0, 120, 1],
    ],
  ],
];

function buildControls() {
  const root = document.getElementById("controls");
  root.innerHTML = CONTROLS.map(
    ([title, items]) => `
    <div class="group"><h3>${title.toUpperCase()}</h3>
      ${items
        .map(
          ([key, label, min, max, step]) => `
        <div class="ctl">
          <label>${label}<span id="v_${key}">${state[key]}</span></label>
          <input type="range" id="c_${key}" min="${min}" max="${max}" step="${step}" value="${state[key]}">
        </div>`,
        )
        .join("")}
    </div>`,
  ).join("");

  CONTROLS.flatMap(([, items]) => items).forEach(([key]) => {
    const input = document.getElementById("c_" + key);
    input.addEventListener("input", () => {
      state[key] = Number(input.value);
      document.getElementById("v_" + key).textContent = input.value;
      update();
    });
  });
}

async function init() {
  M = await createFlightDyn();
  ready = true;
  loadingEl.style.display = "none";
  console.log("ready");
  buildScene();
  buildControls();
  update();
}

function update() {
  const o = runSolve();
  if (!o) return;
  renderCards(o);
  updateScene(o);
}

init().catch((err) => {
  loadingEl.textContent = "WASM LOAD FAILED";
  console.error(err);
});
