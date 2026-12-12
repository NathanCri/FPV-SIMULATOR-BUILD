import { Vector3 } from 'three';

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

// One physics step for the angular velocity (explicit Euler for now).
export function stepAngularVelocity(
  inertia: Vector3,
  omega: Vector3,
  torque: Vector3,
  dt: number,
): Vector3 {
  const alpha = angularAcceleration(inertia, omega, torque);
  return omega.clone().addScaledVector(alpha, dt);
}