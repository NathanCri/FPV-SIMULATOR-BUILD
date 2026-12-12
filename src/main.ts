import * as THREE from 'three';
import { FlightController } from './control/flightController';
import { CameraRig } from './render/cameras';
import { Hud } from './render/hud';
import { createQuadModel, spinPropellers } from './render/quadModel';
import { PHYSICS_DT } from './physics/constants';
import { GROUND_CLEARANCE, applyGround } from './physics/ground';
import { createRacingMotor } from './physics/motors';
import { createRacingQuad, withAirDrag } from './physics/quadcopter';
import { createVehicle, stepVehicle, type Vehicle } from './physics/vehicle';
import { flightData } from './telemetry/flightData';
import { TelemetryRecorder } from './telemetry/recorder';
import {
  kgToLb,
  metersToFeet,
  msToKmh,
  msToMph,
  radToDeg,
} from './units';

// ---- Simulation setup ----
const params = withAirDrag(createRacingQuad());
const motor = createRacingMotor();
const flight = new FlightController(params);

function newVehicle(): Vehicle {
  const vehicle = createVehicle(0); // motors stopped, quad on the ground
  vehicle.state.position.y = GROUND_CLEARANCE;
  return vehicle;
}

let vehicle = newVehicle();
let paused = false;
let simTime = 0; // s of simulated time since the last reset
const cameraRig = new CameraRig();
const recorder = new TelemetryRecorder();

// Saves the recorded telemetry as a CSV file (opens in Excel or Python)
function downloadCsv() {
  const blob = new Blob([recorder.toCsv()], { type: 'text/csv' });
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = 'telemetry.csv';
  link.click();
  URL.revokeObjectURL(link.href);
}

// ---- Keyboard ----
const pressed = new Set<string>();
const CONTROL_KEYS = new Set([
  'KeyW', 'KeyS', 'KeyA', 'KeyD',
  'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
]);

window.addEventListener('keydown', (event) => {
  if (CONTROL_KEYS.has(event.code) || event.code === 'Space') {
    event.preventDefault(); // stops the arrows and space from scrolling the page
  }
  if (event.code === 'KeyR') {
    vehicle = newVehicle();
    flight.reset();
    simTime = 0;
    recorder.clear();
  } else if (event.code === 'KeyC') {
    cameraRig.nextMode();
  } else if (event.code === 'KeyH') {
    hud.toggle();
  } else if (event.code === 'KeyE') {
    downloadCsv();
  } else if (event.code === 'Space') {
    paused = !paused;
  } else {
    pressed.add(event.code);
  }
});
window.addEventListener('keyup', (event) => pressed.delete(event.code));
window.addEventListener('blur', () => pressed.clear());

// ---- Rendering setup ----
document.body.style.margin = '0';
document.body.style.overflow = 'hidden';

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a2233);
scene.fog = new THREE.Fog(0x1a2233, 30, 120);

scene.add(new THREE.HemisphereLight(0xdde8ff, 0x303848, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.2);
sun.position.set(5, 10, 3);
scene.add(sun);

// Ground: a grid with 1 m cells
scene.add(new THREE.GridHelper(400, 400, 0x5a6a88, 0x2c3548));

// Posts around the field, so that the movement is easy to see
const postMaterial = new THREE.MeshLambertMaterial({ color: 0xe0a030 });
let seed = 12345;
function random(): number {
  seed = (seed * 1664525 + 1013904223) % 4294967296;
  return seed / 4294967296;
}
for (let i = 0; i < 60; i++) {
  const height = 1 + random() * 4;
  const post = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, height, 12), postMaterial);
  const angle = random() * Math.PI * 2;
  const distance = 8 + random() * 40;
  post.position.set(Math.cos(angle) * distance, height / 2, Math.sin(angle) * distance);
  scene.add(post);
}

// Landing pad under the starting point
const pad = new THREE.Mesh(
  new THREE.CylinderGeometry(0.6, 0.6, 0.01, 32),
  new THREE.MeshLambertMaterial({ color: 0x3a6ea5 }),
);
pad.position.y = 0.005;
scene.add(pad);

const quadModel = createQuadModel(params);
scene.add(quadModel.group);

const camera = new THREE.PerspectiveCamera(
  60,
  window.innerWidth / window.innerHeight,
  0.05,
  300,
);

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// ---- On-screen text ----
const overlay = document.createElement('div');
overlay.style.cssText =
  'position:fixed;top:12px;left:12px;padding:10px 14px;color:#e8ecf4;' +
  'background:rgba(0,0,0,0.55);font:14px monospace;white-space:pre;' +
  'border-radius:6px;pointer-events:none;';
document.body.appendChild(overlay);

function sign(value: number, decimals = 1): string {
  return (value >= 0 ? '+' : '') + value.toFixed(decimals);
}

const hud = new Hud();

// ---- Main loop: fixed physics step with an accumulator ----
let accumulator = 0;
let lastTime = performance.now();

function frame(now: number) {
  const elapsed = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  if (!paused) {
    accumulator += elapsed;
    while (accumulator >= PHYSICS_DT) {
      const targets = flight.update(vehicle, pressed, PHYSICS_DT);
      const next = stepVehicle(params, motor, vehicle, targets, PHYSICS_DT);
      vehicle = { ...next, state: applyGround(next.state, PHYSICS_DT) };
      simTime += PHYSICS_DT;
      recorder.record(simTime, flightData(vehicle.state, vehicle.motorSpeeds, motor.maxSpeed));
      accumulator -= PHYSICS_DT;
    }
    spinPropellers(quadModel, vehicle.motorSpeeds, elapsed);
  }

  const { position, orientation } = vehicle.state;
  quadModel.group.position.copy(position);
  quadModel.group.quaternion.copy(orientation);

  // Camera: chase, FPV or fixed (switch with C). The quad is hidden in FPV.
  const pose = cameraRig.update(vehicle.state, elapsed);
  camera.position.copy(pose.position);
  camera.quaternion.copy(pose.orientation);
  if (camera.fov !== pose.fov) {
    camera.fov = pose.fov;
    camera.updateProjectionMatrix();
  }
  quadModel.group.visible = cameraRig.mode !== 'fpv';

  // Values for the screen (conversions only happen here)
  const data = flightData(vehicle.state, vehicle.motorSpeeds, motor.maxSpeed);
  const motorPercent = vehicle.motorSpeeds
    .map((value, i) => `M${i + 1} ${Math.round((100 * value) / motor.maxSpeed)}%`)
    .join('  ');

  overlay.textContent =
    `FPV Simulator - quadcopter, angle mode${paused ? '  (PAUSED)' : ''}\n` +
    `Camera:   ${cameraRig.mode}\n` +
    `Mass:     ${params.mass.toFixed(3)} kg (${kgToLb(params.mass).toFixed(3)} lb)\n` +
    `Altitude: ${data.altitude.toFixed(2)} m (${metersToFeet(data.altitude).toFixed(1)} ft)\n` +
    `Speed:    ${data.speed.toFixed(1)} m/s (${msToKmh(data.speed).toFixed(1)} km/h, ${msToMph(data.speed).toFixed(1)} mph)\n` +
    `Climb:    ${sign(data.climbRate)} m/s\n` +
    `Roll ${sign(radToDeg(data.roll))}°  Pitch ${sign(radToDeg(data.pitch))}°  Heading ${sign(radToDeg(data.heading), 0)}°\n` +
    `Motors:   ${motorPercent}\n` +
    `Time:     ${simTime.toFixed(1)} s\n\n` +
    '[W/S] climb/descend   [A/D] turn left/right\n' +
    '[Arrows] fly forward/back, bank left/right\n' +
    '[C] camera  [H] hud  [E] export CSV  [R] reset  [Space] pause';

  hud.draw(data, recorder);

  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);
