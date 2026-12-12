import { Quaternion, Vector3 } from 'three';
import { integrateOrientation } from './rotation';

// Principal moments of inertia of a solid box, in kg·m².
// Body axes: x = forward (length sx), y = up (height sy), z = right (width sz).
export function boxInertia(
  mass: number,
  sx: number,
  sy: number,
  sz: number,
): Vector3 {
  return new Vector3(
    (mass * (sy * sy + sz * sz)) / 12,
    (mass * (sx * sx + sz * sz)) / 12,
    (mass * (sx * sx + sy * sy)) / 12,
  );
}

// Euler's rotation equations for principal axes, in the BODY frame:
// I * dω/dt = τ - ω × (I ω)
export function angularAcceleration(
  inertia: Vector3,
  omega: Vector3,
  torque: Vector3,
): Vector3 {
  return new Vector3(
    (torque.x - (inertia.z - inertia.y) * omega.y * omega.z) / inertia.x,
    (torque.y - (inertia.x - inertia.z) * omega.z * omega.x) / inertia.y,
    (torque.z - (inertia.y - inertia.x) * omega.x * omega.y) / inertia.z,
  );
}

// One physics step for the angular velocity, using Runge-Kutta 4.
// Much more accurate than explicit Euler for the gyroscopic term.
export function stepAngularVelocity(
  inertia: Vector3,
  omega: Vector3,
  torque: Vector3,
  dt: number,
): Vector3 {
  const k1 = angularAcceleration(inertia, omega, torque);
  const k2 = angularAcceleration(inertia, omega.clone().addScaledVector(k1, dt / 2), torque);
  const k3 = angularAcceleration(inertia, omega.clone().addScaledVector(k2, dt / 2), torque);
  const k4 = angularAcceleration(inertia, omega.clone().addScaledVector(k3, dt), torque);
  return omega
    .clone()
    .addScaledVector(k1, dt / 6)
    .addScaledVector(k2, dt / 3)
    .addScaledVector(k3, dt / 3)
    .addScaledVector(k4, dt / 6);
}

export interface RotationState {
  orientation: Quaternion; // body -> world
  omega: Vector3; // angular velocity, BODY frame, rad/s
}

// One full rotation step: update omega from the torque (RK4), then advance the
// orientation with the average omega of the step (2nd order accurate).
export function stepRotation(
  inertia: Vector3,
  state: RotationState,
  torque: Vector3,
  dt: number,
): RotationState {
  const omega = stepAngularVelocity(inertia, state.omega, torque, dt);
  const omegaMid = state.omega.clone().add(omega).multiplyScalar(0.5);
  const orientation = integrateOrientation(state.orientation, omegaMid, dt);
  return { orientation, omega };
}