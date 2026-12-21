import * as THREE from 'three';
import { Vector3 } from 'three';
import type { QuadState } from '../physics/quadcopter';
import { EFFECT_SCALE } from './cameraDynamics';
import type { CameraEffects } from './cameraDynamics';
import { visionCode } from './vision';
import type { VisionMode } from './vision';

// The look of a real FPV camera: a wide lens that bends the edges (barrel distortion), a
// slow shutter that smears fast movement (motion blur), dark corners, colors that split
// a little at the edges, and noise when the signal is lost. It is only a picture effect: it
// never changes the physics.
export interface FpvLook {
  distortion: number; // 0..~0.5, how much the edges are bent
  pan: [number, number]; // screen units (0..1 = the whole picture) the picture slides during one exposure
  rollBlur: number; // rad the picture turns around its center during one exposure
  zoomBlur: number; // fraction of the radius the picture grows during one exposure (speed)
  vignette: number; // 0..1
  aberration: number; // 0..~0.01
  softness: number; // 0..~0.006, how out of focus the edges of the lens are (the center stays sharp)
  glitch: number; // 0..1
  black: number; // 0..1
  vision: number; // 0 day, 1 night vision, 2 thermal (see vision.ts)
}

export const NO_LOOK: FpvLook = {
  distortion: 0,
  pan: [0, 0],
  rollBlur: 0,
  zoomBlur: 0,
  vignette: 0,
  aberration: 0,
  softness: 0,
  glitch: 0,
  black: 0,
  vision: 0,
};

export const SHUTTER = 0.012; // s: the exposure time that makes the blur (a slow shutter)
const MAX_PAN = 0.09; // the blur never gets longer than this (of the picture)
const MAX_ROLL = 0.25; // rad
const MAX_ZOOM = 0.07;
const SPEED_FOR_FULL_ZOOM = 25; // m/s

const clamp = (value: number, limit: number) => Math.min(Math.max(value, -limit), limit);

// How the picture looks right now. omega: turning speed of the body (rad/s, BODY axes: x = roll,
// y = yaw, z = pitch). tilt: how much the camera is tilted up on the frame (rad).
export function fpvLook(
  state: Pick<QuadState, 'omega' | 'velocity'>,
  tilt: number,
  verticalFov: number,
  level: CameraEffects,
  glitch = 0,
  black = 0,
  vision: VisionMode = 'day',
): FpvLook {
  const scale = EFFECT_SCALE[level];
  // The vision modes are made by the same shader: without the lens effects it only changes the colors
  if (scale === 0 && glitch === 0 && black === 0) return vision === 'day' ? NO_LOOK : { ...NO_LOOK, vision: visionCode(vision) };
  const w = state.omega;
  // The turning speed in the axes of the camera: around the view direction (roll of the
  // picture), the camera's up (the picture slides sideways) and the camera's right (up/down)
  const view = new Vector3(Math.cos(tilt), Math.sin(tilt), 0);
  const up = new Vector3(-Math.sin(tilt), Math.cos(tilt), 0);
  const aroundView = w.dot(view);
  const aroundUp = w.dot(up);
  const aroundRight = w.z;
  const radiansPerScreen = (verticalFov * Math.PI) / 180; // about: the picture is one field of view tall
  const speed = Math.min(state.velocity.length() / SPEED_FOR_FULL_ZOOM, 1);
  return {
    distortion: 0.28,
    pan: [
      clamp((scale * SHUTTER * aroundUp) / radiansPerScreen, MAX_PAN),
      clamp((scale * SHUTTER * aroundRight) / radiansPerScreen, MAX_PAN),
    ],
    rollBlur: clamp(scale * SHUTTER * aroundView, MAX_ROLL),
    zoomBlur: scale * MAX_ZOOM * speed,
    vignette: 0.55 * Math.min(scale, 1.2),
    aberration: 0.009 * Math.min(scale, 1.5),
    softness: 0.0028 * Math.min(scale, 1.2),
    glitch,
    black,
    vision: visionCode(vision),
  };
}

const VERTEX = /* glsl */ `
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = vec4(position.xy, 0.0, 1.0);
}`;

const FRAGMENT = /* glsl */ `
precision highp float;
uniform sampler2D tDiffuse;
uniform float aspect;
uniform float time;
uniform float distortion;
uniform vec2 pan;
uniform float rollBlur;
uniform float zoomBlur;
uniform float vignette;
uniform float aberration;
uniform float softness;
uniform float glitch;
uniform float black;
uniform float vision;
uniform vec3 skyColor;
varying vec2 vUv;

float hash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7)) + time) * 43758.5453);
}

// Heat colors, from cold to hot: black, purple, red, orange, yellow, white
vec3 ironbow(float t) {
  vec3 c = mix(vec3(0.0, 0.0, 0.05), vec3(0.35, 0.0, 0.55), smoothstep(0.0, 0.25, t));
  c = mix(c, vec3(0.85, 0.1, 0.15), smoothstep(0.25, 0.5, t));
  c = mix(c, vec3(1.0, 0.65, 0.0), smoothstep(0.5, 0.75, t));
  return mix(c, vec3(1.0, 1.0, 0.75), smoothstep(0.75, 1.0, t));
}

vec2 rotate(vec2 p, float a) {
  float c = cos(a);
  float s = sin(a);
  return vec2(c * p.x - s * p.y, s * p.x + c * p.y);
}

void main() {
  vec2 uv = vUv;

  // Signal lost: bands of the picture slide sideways, and noise takes over
  if (glitch > 0.0) {
    float band = floor(uv.y * 38.0);
    float r = hash(vec2(band, floor(time * 24.0)));
    if (r > 1.0 - 0.75 * glitch) uv.x += (hash(vec2(band, 3.7 + floor(time * 24.0))) - 0.5) * 0.7 * glitch;
    uv.y = floor(uv.y * mix(2000.0, 60.0, glitch)) / mix(2000.0, 60.0, glitch);
  }

  // Wide lens: the edges are squeezed toward the center. Work in a square space (x scaled by the aspect)
  vec2 p = (uv - 0.5) * vec2(aspect, 1.0) * 2.0;
  float r2 = dot(p, p);
  p *= (1.0 + distortion * r2) * (distortion > 0.0 ? 0.72 : 1.0); // (the 0.72 keeps the picture full after the squeeze)
  vec2 q = p / vec2(aspect, 1.0) * 0.5;

  // Slow shutter: average several samples along the movement of the picture
  vec3 sum = vec3(0.0);
  const int TAPS = 12;
  for (int i = 0; i < TAPS; i++) {
    float t = float(i) / float(TAPS - 1) - 0.5;
    vec2 s = rotate(q * vec2(aspect, 1.0), rollBlur * t) / vec2(aspect, 1.0);
    s = s * (1.0 + zoomBlur * t) + pan * t;
    // A cheap lens is sharp in the middle and soft at the edges: every tap also moves around a small
    // circle, as far as the edge is far (the points of the circle are spread by the golden angle)
    float k = float(i);
    s += vec2(cos(k * 2.39996), sin(k * 2.39996)) * sqrt((k + 0.5) / float(TAPS)) * softness * r2 * r2;
    vec2 d = s * aberration * 1.5;
    vec3 c;
    c.r = texture2D(tDiffuse, clamp(vec2(0.5) + s + d, 0.001, 0.999)).r;
    c.g = texture2D(tDiffuse, clamp(vec2(0.5) + s, 0.001, 0.999)).g;
    c.b = texture2D(tDiffuse, clamp(vec2(0.5) + s - d, 0.001, 0.999)).b;
    sum += c;
  }
  vec3 color = sum / float(TAPS);

  float luma = dot(color, vec3(0.3, 0.59, 0.11));
  if (vision > 0.5 && vision < 1.5) {
    // Night vision: the dim light is brought up (a soft curve), shown in green, with the grain of a camera at high gain
    float grain = hash(vUv * vec2(960.0, 540.0) + time * 37.0) - 0.5;
    float g = clamp(1.0 - exp(-luma * 14.0) + grain * 0.22, 0.0, 1.0);
    color = vec3(0.16, 1.0, 0.32) * g;
  } else if (vision >= 1.5) {
    // Thermal: no light needed. Things that are warm are bright. The sky (and what the fog has taken into the distance)
    // is the color of the sky and is cold; the sunlit and the warm colors are hot; plants are cooler
    float skyness = 1.0 - smoothstep(0.0, 0.3, distance(color, skyColor));
    float heat = clamp(0.28 + 0.8 * luma + 1.0 * (color.r - color.b) - 0.35 * max(color.g - color.r, 0.0), 0.0, 1.0);
    heat *= 1.0 - skyness;
    heat = clamp(heat + (hash(vUv * vec2(640.0, 360.0) + time * 20.0) - 0.5) * 0.04, 0.0, 1.0);
    color = ironbow(heat);
  }

  // Dark corners
  float edge = length((vUv - 0.5) * vec2(aspect * 0.55, 1.0));
  color *= 1.0 - vignette * smoothstep(0.35, 0.95, edge);

  // Noise and scan lines when the signal is lost
  if (glitch > 0.0) {
    float n = hash(vUv * vec2(640.0, 360.0) + time * 60.0);
    float gray = dot(color, vec3(0.3, 0.59, 0.11));
    color = mix(color, vec3(gray * 0.6 + n * 0.7), glitch * 0.85);
    color *= 0.85 + 0.15 * sin(vUv.y * 900.0);
  }
  color *= 1.0 - black;

  gl_FragColor = vec4(color, 1.0);
  #include <colorspace_fragment>
}`;

// Draws the scene into a texture and then onto the screen through the shader above.
export class FpvPostProcess {
  private readonly renderer: THREE.WebGLRenderer;
  private readonly target: THREE.WebGLRenderTarget;
  private readonly screen: THREE.Scene;
  private readonly orthographic = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private readonly material: THREE.ShaderMaterial;
  private time = 0;

  constructor(renderer: THREE.WebGLRenderer) {
    this.renderer = renderer;
    const size = renderer.getDrawingBufferSize(new THREE.Vector2());
    this.target = new THREE.WebGLRenderTarget(size.x, size.y, {
      type: THREE.HalfFloatType,
      samples: 4,
    });
    this.material = new THREE.ShaderMaterial({
      vertexShader: VERTEX,
      fragmentShader: FRAGMENT,
      uniforms: {
        tDiffuse: { value: this.target.texture },
        aspect: { value: size.x / size.y },
        time: { value: 0 },
        distortion: { value: 0 },
        pan: { value: new THREE.Vector2() },
        rollBlur: { value: 0 },
        zoomBlur: { value: 0 },
        vignette: { value: 0 },
        aberration: { value: 0 },
        softness: { value: 0 },
        glitch: { value: 0 },
        black: { value: 0 },
        vision: { value: 0 },
        skyColor: { value: new THREE.Color(0x9cc3e6) },
      },
      depthTest: false,
      depthWrite: false,
    });
    this.screen = new THREE.Scene();
    this.screen.add(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.material));
  }

  resize() {
    const size = this.renderer.getDrawingBufferSize(new THREE.Vector2());
    this.target.setSize(size.x, size.y);
    this.material.uniforms.aspect!.value = size.x / size.y;
  }

  render(scene: THREE.Scene, camera: THREE.Camera, look: FpvLook, dt: number) {
    this.time += dt;
    const u = this.material.uniforms;
    u.time!.value = this.time % 1000;
    u.distortion!.value = look.distortion;
    (u.pan!.value as THREE.Vector2).set(look.pan[0], look.pan[1]);
    u.rollBlur!.value = look.rollBlur;
    u.zoomBlur!.value = look.zoomBlur;
    u.vignette!.value = look.vignette;
    u.aberration!.value = look.aberration;
    u.softness!.value = look.softness;
    u.glitch!.value = look.glitch;
    u.black!.value = look.black;
    u.vision!.value = look.vision;
    const background = scene.background;
    if (background instanceof THREE.Color) (u.skyColor!.value as THREE.Color).copy(background);
    this.renderer.setRenderTarget(this.target);
    this.renderer.render(scene, camera);
    this.renderer.setRenderTarget(null);
    this.renderer.render(this.screen, this.orthographic);
  }
}
