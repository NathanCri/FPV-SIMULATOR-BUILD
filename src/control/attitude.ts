import { Quaternion, Vector3 } from 'three';
import { Pid, type PidGains } from './pid';
import { quatFromAxisAngle } from '../physics/rotation';

export interface AttitudeGains {
  angleP: number; // 1/s: desired rate = angleP * angle error
  maxRate: number; // rad/s: limit of the desired rate on each axis
  rate: PidGains; // rate error (rad/s) -> angular acceleration (rad/s²)
  integralLimit: number; // rad/s²: limit of the integral term of each rate PID
}

export function createRacingGains(): AttitudeGains {
  return {
    angleP: 6,
    maxRate: 6,
    rate: { kp: 18, ki: 1, kd: 0.3 },
    integralLimit: 5,
  };
}

const X_AXIS = new Vector3(1, 0, 0);
const Y_AXIS = new Vector3(0, 1, 0);
const Z_AXIS = new Vector3(0, 0, 1);

// Target orientation from the pilot angles (radians):
// roll > 0 banks to the right, pitch > 0 raises the nose, yaw is the heading
// around the world +y axis. Yaw is applied first, then roll, then pitch.
export function targetOrientation(
  roll: number,
  pitch: number,
  yaw: number,
): Quaternion {
  return quatFromAxisAngle(Y_AXIS, yaw)
    .multiply(quatFromAxisAngle(X_AXIS, roll))
    .multiply(quatFromAxisAngle(Z_AXIS, pitch));
}

// Rotation vector (axis * angle, in rad) that takes `current` to `target`,
// expressed in the BODY frame, following the shortest way.
export function orientationError(
  current: Quaternion,
  target: Quaternion,
): Vector3 {
  const error = current.clone().invert().multiply(target);
  if (error.w < 0) {
    error.set(-error.x, -error.y, -error.z, -error.w);
  }
  const sine = Math.sqrt(error.x ** 2 + error.y ** 2 + error.z ** 2);
  if (sine < 1e-9) return new Vector3(0, 0, 0);
  const angle = 2 * Math.atan2(sine, error.w);
  return new Vector3(error.x, error.y, error.z).multiplyScalar(angle / sine);
}

// Angle mode: orientation error -> desired rate (P) -> torque (PID on the rate).
export class AttitudeController {
  private gains: AttitudeGains;
  private inertia: Vector3;
  private pids: [Pid, Pid, Pid];

  constructor(gains: AttitudeGains, inertia: Vector3) {
    this.gains = gains;
    this.inertia = inertia;
    this.pids = [
      new Pid(gains.rate, gains.integralLimit),
      new Pid(gains.rate, gains.integralLimit),
      new Pid(gains.rate, gains.integralLimit),
    ];
  }

  // Returns the torque to apply, in N·m, BODY frame.
  update(
    orientation: Quaternion,
    omega: Vector3,
    target: Quaternion,
    dt: number,
  ): Vector3 {
    const { angleP, maxRate } = this.gains;
    const angleError = orientationError(orientation, target);

    // Outer loop: how fast we want to rotate (limited to maxRate)
    const clampRate = (value: number) => Math.min(Math.max(value, -maxRate), maxRate);
    const wantedRate = new Vector3(
      clampRate(angleP * angleError.x),
      clampRate(angleP * angleError.y),
      clampRate(angleP * angleError.z),
    );

    return this.torqueForRate(wantedRate, omega, dt);
  }

  // Acro mode: there is no angle loop, the pilot gives the wanted rate (rad/s, BODY
  // frame: x = roll, y = yaw, z = pitch) and only the rate loop works.
  updateRate(omega: Vector3, wantedRate: Vector3, dt: number): Vector3 {
    return this.torqueForRate(wantedRate, omega, dt);
  }

  private torqueForRate(wantedRate: Vector3, omega: Vector3, dt: number): Vector3 {
    // Inner loop: angular acceleration needed to reach that rate
    const acceleration = new Vector3(
      this.pids[0].update(wantedRate.x - omega.x, dt),
      this.pids[1].update(wantedRate.y - omega.y, dt),
      this.pids[2].update(wantedRate.z - omega.z, dt),
    );

    // torque = I·alpha, plus the gyroscopic term so that the Euler equations
    // I·dω/dt = τ − ω × (I·ω) end up with exactly the wanted acceleration.
    const iOmega = omega.clone().multiply(this.inertia);
    return acceleration
      .multiply(this.inertia)
      .add(omega.clone().cross(iOmega));
  }

  reset() {
    this.pids.forEach((pid) => pid.reset());
  }
}
