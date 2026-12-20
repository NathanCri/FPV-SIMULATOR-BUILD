import { Vector3 } from 'three';
import { GRAVITY } from '../physics/constants';

// How strong the camera effects are. [K] cycles through them.
export type CameraEffects = 'off' | 'subtle' | 'normal' | 'strong';
export const CAMERA_EFFECT_LEVELS: readonly CameraEffects[] = ['off', 'subtle', 'normal', 'strong'];
export const EFFECT_SCALE: Record<CameraEffects, number> = {
  off: 0,
  subtle: 0.5,
  normal: 1,
  strong: 1.8,
};

// The camera of a real FPV drone is on a soft mount: when the drone speeds up, slows
// down or hits a bump, the camera lags behind and swings back like a mass on a spring.
// Each swing is a damped spring: x'' = w^2 (target - x) - 2 zeta w x'.
class Spring {
  x = 0;
  v = 0;

  step(dt: number, target: number, omega: number, zeta: number) {
    const steps = Math.max(1, Math.ceil(dt / MAX_SUBSTEP));
    const h = dt / steps;
    for (let i = 0; i < steps; i++) {
      this.v += (omega * omega * (target - this.x) - 2 * zeta * omega * this.v) * h;
      this.x += this.v * h;
    }
  }

  reset() {
    this.x = 0;
    this.v = 0;
  }
}

const MAX_SUBSTEP = 1 / 250; // s, keeps the spring stable even with a slow frame

// The mount: stiffness (rad/s) and damping of each swing, and how much the camera
// moves for each m/s2 of acceleration (static deflection = gain * acceleration).
export const MOUNT = {
  pitchOmega: 14,
  pitchZeta: 0.35,
  pitchGain: 0.0025, // rad per m/s2: forward acceleration tilts the view up
  rollOmega: 14,
  rollZeta: 0.35,
  rollGain: 0.0025, // rad per m/s2: side acceleration leans the view the other way
  liftOmega: 12,
  liftZeta: 0.3,
  liftGain: 0.0008, // m per m/s2: upward acceleration pushes the camera down
  maxAcceleration: 12 * GRAVITY, // m/s2, a crash is clamped so it does not throw the camera away
  vibrationPitch: 0.0035, // rad at full throttle
  vibrationRoll: 0.003, // rad at full throttle
  vibrationLift: 0.002, // m at full throttle
  fovPerSpeed: 8, // degrees of extra field of view at the speed below
  fovFullSpeed: 20, // m/s
} as const;

// What the mount does to the FPV camera right now.
export interface MountOffsets {
  pitch: number; // rad, added to the tilt of the camera (positive = looks up)
  roll: number; // rad, around the camera axis (positive = right side down)
  lift: number; // m, along the body up axis
  fovAdd: number; // degrees
}

export const NO_OFFSETS: MountOffsets = { pitch: 0, roll: 0, lift: 0, fovAdd: 0 };

// A smooth wobble that depends only on the time (the same every run): a sum of sines
// that do not repeat. At 60 frames per second it looks like the shake of the propellers.
const VIBRATION_FREQUENCIES = [37.1, 53.7, 71.3, 97.9];
export function vibration(time: number, channel: number): number {
  let sum = 0;
  for (let i = 0; i < VIBRATION_FREQUENCIES.length; i++) {
    const f = VIBRATION_FREQUENCIES[i] as number;
    sum += Math.sin(2 * Math.PI * f * time + channel * 2.1 + i * 1.3);
  }
  return sum / Math.sqrt(VIBRATION_FREQUENCIES.length) / Math.SQRT2; // about +-1, RMS 0.5
}

export class CameraDynamics {
  private readonly pitch = new Spring();
  private readonly roll = new Spring();
  private readonly lift = new Spring();
  private time = 0;

  // dt: s of real time since the last call. accelBody: acceleration of the drone in
  // its own axes (x forward, y up, z right), m/s2, without gravity. throttle: 0..1.
  // speed: m/s over the ground.
  step(
    dt: number,
    accelBody: Vector3,
    throttle: number,
    speed: number,
    level: CameraEffects,
  ): MountOffsets {
    const scale = EFFECT_SCALE[level];
    if (dt <= 0) return this.offsets(throttle, speed, scale);
    this.time += dt;
    const a = accelBody.clone();
    if (a.length() > MOUNT.maxAcceleration) a.setLength(MOUNT.maxAcceleration);
    this.pitch.step(dt, MOUNT.pitchGain * a.x, MOUNT.pitchOmega, MOUNT.pitchZeta);
    this.roll.step(dt, -MOUNT.rollGain * a.z, MOUNT.rollOmega, MOUNT.rollZeta);
    this.lift.step(dt, -MOUNT.liftGain * a.y, MOUNT.liftOmega, MOUNT.liftZeta);
    return this.offsets(throttle, speed, scale);
  }

  private offsets(throttle: number, speed: number, scale: number): MountOffsets {
    const shake = Math.min(Math.max(throttle, 0), 1) ** 2; // the shake grows with the motor speed
    const fov = Math.min(speed / MOUNT.fovFullSpeed, 1);
    return {
      pitch: scale * (this.pitch.x + MOUNT.vibrationPitch * shake * vibration(this.time, 0)),
      roll: scale * (this.roll.x + MOUNT.vibrationRoll * shake * vibration(this.time, 1)),
      lift: scale * (this.lift.x + MOUNT.vibrationLift * shake * vibration(this.time, 2)),
      fovAdd: scale * MOUNT.fovPerSpeed * fov,
    };
  }

  reset() {
    this.pitch.reset();
    this.roll.reset();
    this.lift.reset();
    this.time = 0;
  }
}
