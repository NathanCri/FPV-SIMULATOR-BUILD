import * as THREE from 'three';
import { stepFreeFall, type FallState } from './physics/freeFall';
import { PHYSICS_DT } from './physics/constants';

const START_HEIGHT = 20; // m
const RADIUS = 0.5; // m

document.body.style.margin = '0';

// Rendering setup
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x87ceeb);

const camera = new THREE.PerspectiveCamera(
  60,
  window.innerWidth / window.innerHeight,
  0.1,
  500,
);
camera.position.set(15, 10, 25);
camera.lookAt(0, 8, 0);

scene.add(new THREE.GridHelper(100, 100)); // ground at y = 0

const ball = new THREE.Mesh(
  new THREE.SphereGeometry(RADIUS, 32, 16),
  new THREE.MeshNormalMaterial(),
);
scene.add(ball);

// Physics state (SI units, see CONVENTIONS.md)
let state: FallState = { y: START_HEIGHT, vy: 0 };

// Click anywhere to drop the ball again
window.addEventListener('click', () => {
  state = { y: START_HEIGHT, vy: 0 };
});

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// Fixed physics step with an accumulator, independent of screen FPS
let accumulator = 0;
let lastTime = performance.now();

function frame(now: number) {
  accumulator += Math.min((now - lastTime) / 1000, 0.1);
  lastTime = now;

  while (accumulator >= PHYSICS_DT) {
    if (state.y > RADIUS) {
      state = stepFreeFall(state, PHYSICS_DT);
    }
    accumulator -= PHYSICS_DT;
  }

  // Simple ground contact: the ball rests on the floor
  if (state.y <= RADIUS) {
    state = { y: RADIUS, vy: 0 };
  }

  ball.position.y = state.y;
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);