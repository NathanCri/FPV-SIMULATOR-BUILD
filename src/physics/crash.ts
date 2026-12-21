import { Vector3 } from 'three';
import { ROTOR_HEIGHT, DEFAULT_PROPELLER_RADIUS } from './groundEffect';
import type { QuadParams, QuadState } from './quadcopter';

// CRASHES: a surface pushes the drone at the propeller that touches it, not at the center
// of mass, so the push also turns the drone:
//
//     turn = inertia^-1 · (r x J)      J = mass · (change of velocity), r = the point that touches

export const CRASH_IMPACT = 6; // m/s, a harder hit than this stops the motors
const MAX_CRASH_SPIN = 20; // rad/s, the rest of the energy breaks propellers and bends the frame
const SAME_CONTACT = 0.01; // m, propellers this close to the surface touch it together
const SETTLE_TIME = 0.1; // s, how fast a drone lying on a surface stops turning
const REST_SPIN = 0.5; // rad/s, slower than this it is at rest

// before: the state just before the contact; after: the same state after the surface pushed it.
export function crashSpin(params: QuadParams, before: QuadState, after: QuadState): QuadState {
  const push = after.velocity.clone().sub(before.velocity).multiplyScalar(params.mass); // N·s, world
  if (push.lengthSq() < 1e-12) return after;
  const normal = push.clone().normalize(); // away from the surface
  const radius = params.propellerRadius ?? DEFAULT_PROPELLER_RADIUS;

  // The outer tip of each propeller, from the center of mass, in the world frame
  const tips = (params.motorPositions ?? []).map((motor) => {
    const out = new Vector3(motor.x, 0, motor.z).normalize().multiplyScalar(radius);
    return motor.clone().add(out).setY(motor.y + ROTOR_HEIGHT).applyQuaternion(after.orientation);
  });
  if (tips.length === 0) return after;

  // The ones that are nearest to the surface are the ones that touch it
  const nearest = Math.min(...tips.map((tip) => tip.dot(normal)));
  const touching = tips.filter((tip) => tip.dot(normal) < nearest + SAME_CONTACT);
  const point = touching.reduce((sum, tip) => sum.add(tip), new Vector3()).divideScalar(touching.length);

  const kick = point.cross(push).applyQuaternion(after.orientation.clone().invert()); // body frame
  const omega = after.omega.clone().add(kick.divide(params.inertia)).clampLength(0, MAX_CRASH_SPIN);
  return { ...after, omega };
}

// A drone with the motors off that touches something: it falls flat (on its feet or on its back) and stops turning.
export function settle(params: QuadParams, before: QuadState, after: QuadState, dt: number): QuadState {
  const state = crashSpin(params, before, after);
  const omega = state.omega.clone().multiplyScalar(Math.exp(-dt / SETTLE_TIME));
  return { ...state, omega: omega.length() < REST_SPIN ? new Vector3() : omega };
}