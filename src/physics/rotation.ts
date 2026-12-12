import { Quaternion, Vector3 } from 'three';

// Rotation of `angle` radians around `axis` (right-hand rule, see CONVENTIONS.md).
export function quatFromAxisAngle(axis: Vector3, angle: number): Quaternion {
  return new Quaternion().setFromAxisAngle(axis.clone().normalize(), angle);
}

// Body frame -> world frame.
export function bodyToWorld(q: Quaternion, v: Vector3): Vector3 {
  return v.clone().applyQuaternion(q);
}

// World frame -> body frame (the inverse rotation).
export function worldToBody(q: Quaternion, v: Vector3): Vector3 {
  return v.clone().applyQuaternion(q.clone().invert());
}

// Advance the orientation by one step. omegaBody is in the BODY frame, so the
// small rotation multiplies on the right: q_new = q * dq.
// Exact for a constant omega during the step (same as dq/dt = 1/2 q (omega, 0)).
export function integrateOrientation(
  q: Quaternion,
  omegaBody: Vector3,
  dt: number,
): Quaternion {
  const angle = omegaBody.length() * dt;
  if (angle < 1e-12) return q.clone();
  const dq = quatFromAxisAngle(omegaBody, angle);
  return q.clone().multiply(dq).normalize();
}