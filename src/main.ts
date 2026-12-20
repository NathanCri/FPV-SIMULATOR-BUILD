import * as THREE from 'three';
import { PHYSICS_DT } from './physics/constants';
import { CameraRig } from './render/cameras';
import { Hud } from './render/hud';
import { EditorPanel } from './editor/editorPanel';
import { WIND_PRESETS, Wind } from './physics/wind';
import { AirplaneSimulation } from './simulations/airplaneSimulation';
import { createSimulation } from './simulations/factory';
import { QuadSimulation } from './simulations/quadSimulation';
import type { Simulation } from './simulations/types';
import { flightData } from './telemetry/flightData';
import { TelemetryRecorder } from './telemetry/recorder';
import {
  kgToLb,
  metersToFeet,
  msToKmh,
  msToMph,
  radToDeg,
} from './units';

// ---- Vehicles: [V] switches between them ----
const simulations: Simulation[] = [new QuadSimulation(), new AirplaneSimulation()];
let current = 0;
let sim: Simulation = simulations[0] as Simulation;

// The wind is the same for all the vehicles. [N] changes it: calm, light, moderate, strong.
let windIndex = 0;
let windChanges = 0;
let wind = new Wind(WIND_PRESETS[0], 1);
for (const vehicle of simulations) vehicle.setWind(wind);

let paused = false;
let simTime = 0; // s of simulated time since the last reset
const cameraRig = new CameraRig(sim.cameras);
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

function resetSimulation() {
  sim.reset();
  simTime = 0;
  recorder.clear();
}

// ---- Rendering setup ----
document.body.style.margin = '0';
document.body.style.overflow = 'hidden';

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a2233);
scene.fog = new THREE.Fog(0x1a2233, 40, 260);

scene.add(new THREE.HemisphereLight(0xdde8ff, 0x303848, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.2);
sun.position.set(5, 10, 3);
scene.add(sun);

// Ground: a grid with 1 m cells
scene.add(new THREE.GridHelper(600, 600, 0x5a6a88, 0x2c3548));

// Posts around the field, so that the movement is easy to see
const postMaterial = new THREE.MeshLambertMaterial({ color: 0xe0a030 });
let seed = 12345;
function random(): number {
  seed = (seed * 1664525 + 1013904223) % 4294967296;
  return seed / 4294967296;
}
function addPost(minDistance: number, rangeDistance: number, maxHeight: number) {
  const height = 1 + random() * maxHeight;
  const post = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, height, 12), postMaterial);
  const angle = random() * Math.PI * 2;
  const distance = minDistance + random() * rangeDistance;
  post.position.set(Math.cos(angle) * distance, height / 2, Math.sin(angle) * distance);
  scene.add(post);
}
for (let i = 0; i < 60; i++) addPost(8, 40, 4); // near the start (for the quad)
for (let i = 0; i < 140; i++) addPost(50, 200, 8); // far away (for the airplane)

// Landing pad under the quad's starting point
const pad = new THREE.Mesh(
  new THREE.CylinderGeometry(0.6, 0.6, 0.01, 32),
  new THREE.MeshLambertMaterial({ color: 0x3a6ea5 }),
);
pad.position.y = 0.005;
scene.add(pad);

// Runway of the airplane: 100 m long, 6 m wide, starting 10 m behind the airplane
const runway = new THREE.Group();
const strip = new THREE.Mesh(
  new THREE.BoxGeometry(100, 0.02, 6),
  new THREE.MeshLambertMaterial({ color: 0x4a4f5c }),
);
strip.position.set(40, 0.01, 0);
runway.add(strip);
const markMaterial = new THREE.MeshLambertMaterial({ color: 0xe8ecf4 });
for (let x = -8; x < 90; x += 6) {
  const mark = new THREE.Mesh(new THREE.BoxGeometry(3, 0.022, 0.2), markMaterial);
  mark.position.set(x + 1.5, 0.012, 0);
  runway.add(mark);
}
scene.add(runway);

// Show the right things for the chosen vehicle
function selectVehicle(index: number) {
  scene.remove(sim.model);
  current = index;
  sim = simulations[current] as Simulation;
  sim.setWind(wind);
  scene.add(sim.model);
  cameraRig.setConfig(sim.cameras);
  pad.visible = !sim.hasRunway;
  runway.visible = sim.hasRunway;
  resetSimulation();
}

const camera = new THREE.PerspectiveCamera(
  60,
  window.innerWidth / window.innerHeight,
  0.05,
  500,
);

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// ---- Drone editor: [B] ----
// "Fly this design" builds a new simulation from the edited drone and puts it in
// the place of the vehicle of the same type.
const editor = new EditorPanel(sim.drone, {
  onFly(drone) {
    const index = simulations.findIndex((s) => s.drone.type === drone.type);
    simulations[index] = createSimulation(drone);
    editor.close();
    selectVehicle(index);
  },
  onClose() {
    pressed.clear();
  },
});

// ---- Keyboard ----
const pressed = new Set<string>();
const CONTROL_KEYS = new Set(simulations.flatMap((s) => [...s.controlKeys]));

// While the editor is open the keys are for typing in it, not for flying
function typingInAField(event: KeyboardEvent): boolean {
  const target = event.target;
  return target instanceof HTMLInputElement || target instanceof HTMLSelectElement || target instanceof HTMLTextAreaElement;
}

window.addEventListener('keydown', (event) => {
  if (typingInAField(event)) return;
  if (event.code === 'KeyB') {
    if (editor.isOpen) editor.close();
    else editor.open(sim.drone);
    return;
  }
  if (editor.isOpen) {
    if (event.code === 'Escape') editor.close();
    return; // the vehicle does not move while you edit it
  }
  if (CONTROL_KEYS.has(event.code) || event.code === 'Space') {
    event.preventDefault(); // stops the arrows and space from scrolling the page
  }
  if (event.repeat) return;
  if (event.code === 'KeyR') {
    resetSimulation();
  } else if (event.code === 'KeyV') {
    selectVehicle((current + 1) % simulations.length);
  } else if (event.code === 'KeyC') {
    cameraRig.nextMode();
  } else if (event.code === 'KeyH') {
    hud.toggle();
  } else if (event.code === 'KeyE') {
    downloadCsv();
  } else if (event.code === 'KeyN') {
    windIndex = (windIndex + 1) % WIND_PRESETS.length;
    windChanges++;
    // a different seed each time, so each change gives new gusts
    wind = new Wind(WIND_PRESETS[windIndex], 100 + windChanges);
    for (const vehicle of simulations) vehicle.setWind(wind);
  } else if (event.code === 'KeyP') {
    partsPanel.style.display = partsPanel.style.display === 'none' ? 'block' : 'none';
  } else if (event.code === 'Space') {
    paused = !paused;
  } else {
    sim.handleKey(event.code);
    if (event.code === 'KeyF') {
      simTime = 0;
      recorder.clear();
    }
    pressed.add(event.code);
  }
});
window.addEventListener('keyup', (event) => {
  if (!typingInAField(event)) pressed.delete(event.code);
});
window.addEventListener('blur', () => pressed.clear());

// ---- On-screen text ----
const overlay = document.createElement('div');
overlay.style.cssText =
  'position:fixed;top:12px;left:12px;padding:10px 14px;color:#e8ecf4;' +
  'background:rgba(0,0,0,0.55);font:14px monospace;white-space:pre;' +
  'border-radius:6px;pointer-events:none;';
document.body.appendChild(overlay);

// The table of parts (kg and lb), at the bottom left. Show/hide with [P].
const partsPanel = document.createElement('div');
partsPanel.style.cssText =
  'position:fixed;bottom:12px;left:12px;padding:10px 14px;color:#e8ecf4;display:none;' +
  'background:rgba(0,0,0,0.55);font:13px monospace;white-space:pre;' +
  'border-radius:6px;pointer-events:none;';
document.body.appendChild(partsPanel);

function sign(value: number, decimals = 1): string {
  return (value >= 0 ? '+' : '') + value.toFixed(decimals);
}

const hud = new Hud();

selectVehicle(0);

// ---- Main loop: fixed physics step with an accumulator ----
let accumulator = 0;
let lastTime = performance.now();

function frame(now: number) {
  const elapsed = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  if (!paused && !editor.isOpen) {
    accumulator += elapsed;
    while (accumulator >= PHYSICS_DT) {
      sim.step(pressed, PHYSICS_DT);
      simTime += PHYSICS_DT;
      recorder.record(
        simTime,
        flightData(sim.state, sim.motorSpeeds, sim.maxMotorSpeed, sim.groundOffset),
      );
      accumulator -= PHYSICS_DT;
    }
    sim.updateModel(elapsed);
  } else {
    sim.updateModel(0);
  }

  // Camera: chase, FPV or fixed (switch with C). The vehicle is hidden in FPV.
  const pose = cameraRig.update(sim.state, elapsed);
  camera.position.copy(pose.position);
  camera.quaternion.copy(pose.orientation);
  if (camera.fov !== pose.fov) {
    camera.fov = pose.fov;
    camera.updateProjectionMatrix();
  }
  sim.model.visible = cameraRig.mode !== 'fpv';

  // Values for the screen (conversions only happen here)
  const data = flightData(sim.state, sim.motorSpeeds, sim.maxMotorSpeed, sim.groundOffset);

  overlay.textContent =
    `FPV Simulator - ${sim.title}${paused ? '  (PAUSED)' : ''}\n` +
    `Camera:   ${cameraRig.mode}\n` +
    `Mass:     ${sim.mass.toFixed(3)} kg (${kgToLb(sim.mass).toFixed(3)} lb)\n` +
    `Altitude: ${data.altitude.toFixed(2)} m (${metersToFeet(data.altitude).toFixed(1)} ft)\n` +
    `Speed:    ${data.speed.toFixed(1)} m/s (${msToKmh(data.speed).toFixed(1)} km/h, ${msToMph(data.speed).toFixed(1)} mph)\n` +
    `Climb:    ${sign(data.climbRate)} m/s\n` +
    `Roll ${sign(radToDeg(data.roll))}°  Pitch ${sign(radToDeg(data.pitch))}°  Heading ${sign(radToDeg(data.heading), 0)}°\n` +
    sim.infoLines().join('\n') +
    `\nTime:     ${simTime.toFixed(1)} s\n\n` +
    sim.help.join('\n') +
    '\n[C] camera  [H] hud  [P] parts  [B] build  [E] export CSV  [R] reset  [Space] pause  [V] vehicle  [N] wind';

  if (partsPanel.style.display !== 'none') partsPanel.textContent = sim.partLines.join('\n');

  hud.draw(data, recorder);

  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);
