import * as THREE from 'three';
import { PHYSICS_DT } from './physics/constants';
import { BUTTON_KEYS, isMoving, sticksFromAxes } from './control/gamepad';
import { CameraRig } from './render/cameras';
import { FpvPostProcess, NO_LOOK, fpvLook } from './render/fpvEffects';
import { createCityModel } from './render/cityModel';
import { Osd } from './render/osd';
import { CRASH_SPEED, SignalLoss } from './render/signalLoss';
import { Hud } from './render/hud';
import { EditorPanel } from './editor/editorPanel';
import { WIND_PRESETS, Wind } from './physics/wind';
import { createCity } from './world/city';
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
const signal = new SignalLoss(); // the video of the FPV camera is lost for a moment after a crash

// Saves the recorded telemetry as a CSV file (opens in Excel or Python)
function downloadCsv() {
  const blob = new Blob([recorder.toCsv()], { type: 'text/csv' });
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = 'telemetry.csv';
  link.click();
  URL.revokeObjectURL(link.href);
}

// A new drone at the start, upright (the same as at the beginning). The video signal is left alone.
function respawn() {
  sim.reset();
  captureMouse(); // if the browser let go of the mouse during the crash, try to take it back
  simTime = 0;
  recorder.clear();
  cameraRig.reset(); // the swings of the old flight do not carry over
}

function resetSimulation() {
  respawn();
  signal.reset();
}

// ---- Rendering setup ----
document.body.style.margin = '0';
document.body.style.overflow = 'hidden';

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);
const post = new FpvPostProcess(renderer);
const osd = new Osd();

// Text over the picture while the video signal is lost
const signalText = document.createElement('div');
signalText.style.cssText =
  'position:fixed;left:0;right:0;top:48%;text-align:center;pointer-events:none;display:none;' +
  'font:bold 22px monospace;letter-spacing:3px;';
document.body.appendChild(signalText);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a2233);
scene.fog = new THREE.Fog(0x1a2233, 40, 260);

scene.add(new THREE.HemisphereLight(0xdde8ff, 0x303848, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.2);
sun.position.set(5, 10, 3);
scene.add(sun);

// Ground: a grid with 1 m cells
const grid = new THREE.GridHelper(600, 600, 0x5a6a88, 0x2c3548);
scene.add(grid);

// The sky: the old dark one for the airplane and its runway, a daylight one for the city
// (with a soft light that fills the rooms of the buildings)
const cityLight = new THREE.AmbientLight(0xffffff, 0.75);
scene.add(cityLight);
const NIGHT_SKY = new THREE.Color(0x1a2233);
const DAY_SKY = new THREE.Color(0x9cc3e6);
function applySky(city: boolean) {
  const color = city ? DAY_SKY : NIGHT_SKY;
  (scene.background as THREE.Color).copy(color);
  scene.fog = new THREE.Fog(color.getHex(), city ? 60 : 40, city ? 300 : 260);
  cityLight.visible = city;
  grid.visible = !city; // the city has its own streets (a grid under them would flicker through)
}

// Posts around the field, so that the movement is easy to see
// (the city replaces them for the quad; they are still there for the airplane)
const posts = new THREE.Group();
scene.add(posts);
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
  posts.add(post);
}
for (let i = 0; i < 60; i++) addPost(8, 40, 4); // near the start (for the quad)
for (let i = 0; i < 140; i++) addPost(50, 200, 8); // far away (for the airplane)

// The city of the quad: buildings, trees, cars. The same boxes are drawn and hit.
const city = createCity();
const cityModel = createCityModel(city);
scene.add(cityModel);
for (const vehicle of simulations) vehicle.setWorld?.(city.world);
posts.visible = sim.hasRunway;
applySky(!sim.hasRunway);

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
  cityModel.visible = !sim.hasRunway;
  applySky(!sim.hasRunway);
  posts.visible = sim.hasRunway;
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
  post.resize();
});

// ---- Drone editor: [B] ----
// "Fly this design" builds a new simulation from the edited drone and puts it in
// the place of the vehicle of the same type.
const editor = new EditorPanel(sim.drone, {
  onFly(drone) {
    const index = simulations.findIndex((s) => s.drone.type === drone.type);
    simulations[index] = createSimulation(drone);
    simulations[index]?.setWorld?.(city.world); // a drone from the editor flies in the same city
    editor.close();
    selectVehicle(index);
  },
  onClose() {
    pressed.clear();
  },
});

// ---- Game controller (two analog sticks, like the radio of an FPV pilot) ----
let padActive = false; // true once a stick has been moved; a flying key gives the control back to the keyboard
const padButtons: boolean[] = [];

function pollGamepad() {
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  const pad = pads.find((p): p is Gamepad => p !== null && p.connected);
  if (!pad) {
    padActive = false;
  } else {
    const sticks = sticksFromAxes(pad.axes);
    if (isMoving(sticks)) padActive = true;
    pad.buttons.forEach((button, index) => {
      const wasPressed = padButtons[index] === true;
      padButtons[index] = button.pressed;
      const code = BUTTON_KEYS[index];
      if (button.pressed && !wasPressed && code) {
        window.dispatchEvent(new KeyboardEvent('keydown', { code }));
      }
    });
    if (padActive) {
      for (const vehicle of simulations) vehicle.setAnalog?.(sticks);
      return;
    }
  }
  for (const vehicle of simulations) vehicle.setAnalog?.(undefined);
}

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
  if (CONTROL_KEYS.has(event.code)) padActive = false; // a key was pressed: the keyboard flies again
  if (event.repeat) return;
  if (event.code === 'KeyR') {
    resetSimulation();
  } else if (event.code === 'KeyV') {
    selectVehicle((current + 1) % simulations.length);
  } else if (event.code === 'KeyC') {
    cameraRig.nextMode();
  } else if (event.code === 'KeyK') {
    cameraRig.nextEffects();
  } else if (event.code === 'KeyH') {
    // the instruments of the chase and the FPV views are hidden or shown separately
    const view = cameraRig.mode === 'fpv' ? 'fpv' : 'chase';
    panelsShown[view] = !panelsShown[view];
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
    if ((event.code === 'KeyM' || event.code === 'KeyL') && sim.preferredCamera) cameraRig.setMode(sim.preferredCamera);
    // Mouse look: the mouse is captured when it is turned on (a key press is allowed to do that) and
    // let go when it is turned off. If the browser refuses, a click on the picture does it.
    if (event.code === 'KeyL' && sim.lookActive) renderer.domElement.requestPointerLock?.();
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

// ---- Mouse look: pointer lock ----
// A click on the picture captures the mouse (when mouse look is on); [Esc] lets it go.
const mouseCaptured = () => document.pointerLockElement === renderer.domElement;
// The browser may refuse (it wants a click or a key press first): then the banner says what to do
function captureMouse() {
  if (!sim.lookActive || mouseCaptured() || editor.isOpen) return;
  try {
    const result: unknown = renderer.domElement.requestPointerLock?.();
    if (result instanceof Promise) result.catch(() => undefined);
  } catch {
    // refused: a click on the picture does it
  }
}
renderer.domElement.addEventListener('click', captureMouse);
window.addEventListener('mousemove', (event) => {
  if (mouseCaptured() && sim.lookActive) sim.lookMove?.(event.movementX, event.movementY);
});
// left button = fly toward where the camera looks, right button = backward
let mouseButtons = { go: false, back: false };
function sendMouseButtons() {
  sim.setLookButtons?.(mouseButtons.go && mouseCaptured(), mouseButtons.back && mouseCaptured());
}
window.addEventListener('mousedown', (event) => {
  if (!mouseCaptured()) return;
  if (event.button === 0) mouseButtons.go = true;
  if (event.button === 2) mouseButtons.back = true;
  sendMouseButtons();
});
window.addEventListener('mouseup', (event) => {
  if (event.button === 0) mouseButtons.go = false;
  if (event.button === 2) mouseButtons.back = false;
  sendMouseButtons();
});
window.addEventListener('contextmenu', (event) => {
  if (mouseCaptured()) event.preventDefault(); // the right button is a control, not a menu
});
document.addEventListener('pointerlockchange', () => {
  if (!mouseCaptured()) mouseButtons = { go: false, back: false };
  sendMouseButtons();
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

// When the mouse look is on but the mouse is not captured, nothing the mouse does reaches the drone
// (the browser lets go of it for many reasons). The banner says it, also in the FPV view.
const mouseBanner = document.createElement('div');
mouseBanner.style.cssText =
  'position:fixed;left:0;right:0;top:62%;text-align:center;pointer-events:none;display:none;' +
  'color:#ffd23a;font:bold 18px monospace;text-shadow:0 0 6px #000,0 0 3px #000;';
mouseBanner.textContent = 'MOUSE FREE: CLICK THE PICTURE TO CAPTURE IT  ([Esc] frees it)';
document.body.appendChild(mouseBanner);

const hud = new Hud();
const panelsShown = { chase: true, fpv: false }; // [H]: the text panel and the instruments, for each kind of view

selectVehicle(0);

// ---- Main loop: fixed physics step with an accumulator ----
let accumulator = 0;
let lastTime = performance.now();

function frame(now: number) {
  const elapsed = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  pollGamepad();
  let simulated = 0; // s of physics done in this frame (for the camera)
  if (!paused && !editor.isOpen) {
    accumulator += elapsed;
    while (accumulator >= PHYSICS_DT) {
      simulated += PHYSICS_DT;
      sim.step(pressed, PHYSICS_DT);
      simTime += PHYSICS_DT;
      recorder.record(
        simTime,
        flightData(sim.state, sim.motorSpeeds, sim.maxMotorSpeed, sim.groundOffset),
        sim.batteryNow
          ? {
              voltage: sim.batteryNow.voltage,
              current: sim.batteryNow.current,
              drawnMah: sim.batteryNow.drawnMah,
              charge: sim.batteryNow.charge,
              thrustG: sim.thrustG ?? 0,
            }
          : undefined,
      );
      accumulator -= PHYSICS_DT;
    }
    sim.updateModel(elapsed);
  } else {
    sim.updateModel(0);
  }

  // Mouse look turned off (or another vehicle): let the mouse go
  if (mouseCaptured() && !sim.lookActive) document.exitPointerLock();
  mouseBanner.style.display = sim.lookActive && !mouseCaptured() && !editor.isOpen ? 'block' : 'none';
  sendMouseButtons();

  // Camera: chase, FPV or fixed (switch with C). The vehicle is hidden in FPV.
  const motors = sim.motorSpeeds;
  const throttle = motors.length > 0 ? motors.reduce((a: number, b: number) => a + b, 0) / motors.length / sim.maxMotorSpeed : 0;
  const pose = cameraRig.update(sim.state, elapsed, { simDt: simulated, throttle, gimbal: sim.lookAim });
  camera.position.copy(pose.position);
  camera.quaternion.copy(pose.orientation);
  if (camera.fov !== pose.fov) {
    camera.fov = pose.fov;
    camera.updateProjectionMatrix();
  }
  const fpvView = cameraRig.mode === 'fpv';
  // The airplane is hidden in its own FPV view; the quad shows its front arms and propellers at the edges
  sim.setFpvView?.(fpvView);
  sim.model.visible = !fpvView || sim.setFpvView !== undefined;

  // The signal of the FPV video is lost after a crash
  const impact = sim.takeImpact?.() ?? 0;
  if (impact > CRASH_SPEED && fpvView && cameraRig.effects !== 'off') signal.trigger();
  signal.update(elapsed);
  if (signal.takeReconnect()) respawn(); // after a crash: "CAM CONNECTED" and a new drone at the start
  signalText.style.display = signal.text && fpvView ? 'block' : 'none'; // the video of the FPV camera only
  signalText.textContent = signal.text;
  signalText.style.color = signal.phase === 'lost' ? '#ff3030' : '#30ff60';

  // Values for the screen (conversions only happen here)
  const data = flightData(sim.state, sim.motorSpeeds, sim.maxMotorSpeed, sim.groundOffset);

  overlay.textContent =
    `FPV Simulator - ${sim.title}${paused ? '  (PAUSED)' : ''}\n` +
    `Camera:   ${cameraRig.mode}, effects ${cameraRig.effects} [K]\n` +
    `Mass:     ${sim.mass.toFixed(3)} kg (${kgToLb(sim.mass).toFixed(3)} lb)\n` +
    `Altitude: ${data.altitude.toFixed(2)} m (${metersToFeet(data.altitude).toFixed(1)} ft)\n` +
    `Speed:    ${data.speed.toFixed(1)} m/s (${msToKmh(data.speed).toFixed(1)} km/h, ${msToMph(data.speed).toFixed(1)} mph)\n` +
    `Climb:    ${sign(data.climbRate)} m/s\n` +
    `Roll ${sign(radToDeg(data.roll))}°  Pitch ${sign(radToDeg(data.pitch))}°  Heading ${sign(radToDeg(data.heading), 0)}°\n` +
    sim.infoLines().join('\n') +
    (sim.lookActive && !mouseCaptured() ? '\nMouse look is on: CLICK on the picture to capture the mouse ([Esc] lets it go)' : '') +
    `\nTime:     ${simTime.toFixed(1)} s\n\n` +
    sim.help.join('\n') +
    '\n[C] camera  [K] camera look  [H] hud  [P] parts  [B] build  [E] export CSV  [R] reset  [Space] pause  [V] vehicle  [N] wind';

  if (partsPanel.style.display !== 'none') partsPanel.textContent = sim.partLines.join('\n');

  hud.draw(data, recorder);

  const showPanels = fpvView ? panelsShown.fpv : panelsShown.chase;
  hud.setVisible(showPanels);
  overlay.style.display = showPanels ? 'block' : 'none';
  const look = new THREE.Vector3(0, 0, -1).applyQuaternion(pose.orientation);
  osd.show(fpvView, {
    speed: data.speed,
    altitude: data.altitude,
    throttle: data.throttle,
    mode: sim.modeLabel ?? 'FLY',
    fov: sim.hasRunway ? undefined : (2 * Math.atan(Math.tan((pose.fov * Math.PI) / 360) * camera.aspect) * 180) / Math.PI,
    tilt: (sim.cameras.fpvTilt * 180) / Math.PI,
    sticks: sim.stickDisplay,
    aim: (Math.asin(Math.min(Math.max(look.y, -1), 1)) * 180) / Math.PI,
    battery: sim.batteryNow,
    airTime: sim.flightStats?.airTime,
    blink: Math.floor(performance.now() / 500) % 2 === 0,
  });
  const fpvStyle = fpvView
    ? fpvLook(sim.state, sim.cameras.fpvTilt, camera.fov, cameraRig.effects, signal.glitch, signal.black)
    : NO_LOOK;
  if (fpvStyle === NO_LOOK) renderer.render(scene, camera);
  else post.render(scene, camera, fpvStyle, elapsed);
  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);
