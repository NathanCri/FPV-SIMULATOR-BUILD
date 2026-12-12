import * as THREE from 'three';
import {
  boxInertia,
  stepRotation,
  type RotationState,
} from './physics/rigidBody';
import { PHYSICS_DT } from './physics/constants';

// A torque-free box floating in space: 3 m (x) x 2 m (y) x 1 m (z), 12 kg.
// All three inertias are different: x = smallest, y = INTERMEDIATE, z = largest.
const SIZE = new THREE.Vector3(3, 2, 1);
const MASS = 12;
const INERTIA = boxInertia(MASS, SIZE.x, SIZE.y, SIZE.z);

const SPIN = 3; // rad/s around the main axis
const WOBBLE = 0.05; // rad/s, a tiny push on the other two axes
const NO_TORQUE = new THREE.Vector3(0, 0, 0);

interface Preset {
  label: string;
  omega: THREE.Vector3;
}

const PRESETS: Record<string, Preset> = {
  '1': {
    label: 'eixo x (menor inércia): ESTÁVEL',
    omega: new THREE.Vector3(SPIN, WOBBLE, WOBBLE),
  },
  '2': {
    label: 'eixo y (inércia INTERMEDIÁRIA): INSTÁVEL, vai capotar!',
    omega: new THREE.Vector3(WOBBLE, SPIN, WOBBLE),
  },
  '3': {
    label: 'eixo z (maior inércia): ESTÁVEL',
    omega: new THREE.Vector3(WOBBLE, WOBBLE, SPIN),
  },
};

// ---- Rendering setup ----
document.body.style.margin = '0';
document.body.style.overflow = 'hidden';

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x10141c);

const camera = new THREE.PerspectiveCamera(
  50,
  window.innerWidth / window.innerHeight,
  0.1,
  200,
);
camera.position.set(6, 4, 9);
camera.lookAt(0, 0, 0);

const grid = new THREE.GridHelper(40, 40, 0x44506a, 0x2a3142);
grid.position.y = -3;
scene.add(grid);

// Faces: +x red, -x dark red, +y green, -y dark green, +z blue, -z dark blue
const faceColors = [0xe74c3c, 0xa93226, 0x2ecc71, 0x1e8449, 0x3498db, 0x21618c];
const geometry = new THREE.BoxGeometry(SIZE.x, SIZE.y, SIZE.z);
const box = new THREE.Mesh(
  geometry,
  faceColors.map((color) => new THREE.MeshBasicMaterial({ color })),
);
box.add(
  new THREE.LineSegments(
    new THREE.EdgesGeometry(geometry),
    new THREE.LineBasicMaterial({ color: 0x000000 }),
  ),
);
box.add(new THREE.AxesHelper(2.5)); // body axes: x red, y green, z blue
scene.add(box);

// ---- On-screen text ----
const overlay = document.createElement('div');
overlay.style.cssText =
  'position:fixed;top:12px;left:12px;padding:10px 14px;color:#e8ecf4;' +
  'background:rgba(0,0,0,0.55);font:14px monospace;white-space:pre;' +
  'border-radius:6px;pointer-events:none;';
document.body.appendChild(overlay);

function fmt(value: number): string {
  return (value >= 0 ? '+' : '') + value.toFixed(2);
}

// ---- Simulation state ----
let currentKey = '2';
let state: RotationState = newState(currentKey);
let time = 0;
let paused = false;

function newState(key: string): RotationState {
  const preset = PRESETS[key];
  return {
    orientation: new THREE.Quaternion(),
    omega: preset ? preset.omega.clone() : new THREE.Vector3(),
  };
}

function restart(key: string) {
  currentKey = key;
  state = newState(key);
  time = 0;
}

window.addEventListener('keydown', (event) => {
  if (PRESETS[event.key]) {
    restart(event.key);
  } else if (event.code === 'Space') {
    paused = !paused;
  }
});

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// ---- Main loop: fixed physics step with an accumulator ----
let accumulator = 0;
let lastTime = performance.now();

function frame(now: number) {
  const elapsed = Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  if (!paused) {
    accumulator += elapsed;
    while (accumulator >= PHYSICS_DT) {
      state = stepRotation(INERTIA, state, NO_TORQUE, PHYSICS_DT);
      time += PHYSICS_DT;
      accumulator -= PHYSICS_DT;
    }
  }

  box.quaternion.copy(state.orientation);

  const preset = PRESETS[currentKey];
  overlay.textContent =
    'Caixa sem torque (3 x 2 x 1 m, 12 kg)\n' +
    `Inércia (kg·m²): x ${INERTIA.x.toFixed(1)}  y ${INERTIA.y.toFixed(1)}  z ${INERTIA.z.toFixed(1)}\n` +
    `Giro: ${preset ? preset.label : ''}\n` +
    `t = ${time.toFixed(2)} s${paused ? '  (PAUSADO)' : ''}\n` +
    `ωx ${fmt(state.omega.x)}   ωy ${fmt(state.omega.y)}   ωz ${fmt(state.omega.z)}  (rad/s)\n\n` +
    '[1] eixo x   [2] eixo y (capota)   [3] eixo z   [Espaço] pausa';

  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);