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