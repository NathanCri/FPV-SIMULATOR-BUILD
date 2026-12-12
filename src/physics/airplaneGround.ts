import { Quaternion, Vector3 } from 'three';
import { bodyToWorld } from './rotation';
import type { AirplaneState } from './airplane';

// Height of the center of mass when the airplane rolls on its wheels (m).
export const PLANE_GROUND_CLEARANCE = 0.1;

export type FlightStatus = 'flying' | 'landed' | 'crashed';

// Touching the ground faster than this, or tilted more than this, is a crash.
export const MAX_LANDING_SINK_RATE = 3; // m/s
export const MAX_LANDING_TILT = (35 * Math.PI) / 180; // rad

// How fast the airplane slows down while rolling on the grass (s).
const ROLLING_FRICTION_TIME = 4;

const X_AXIS = new Vector3(1, 0, 0);
const Y_AXIS = new Vector3(0, 1, 0);
const Z_AXIS = new Vector3(0, 0, 1);

export interface GroundResult {
  state: AirplaneState;
  status: FlightStatus;
}

// Simple ground for the airplane:
//  - it cannot go under the ground;
//  - touching it too hard or too tilted is a crash (everything stops);
//  - a good landing keeps rolling on the wheels: the wings stay level, the nose
//    can go UP (to take off) but not down through the ground, and friction slows it.
export function applyPlaneGround(
  state: AirplaneState,
  status: FlightStatus,
  dt: number,
): GroundResult {
  if (status === 'crashed') {
    return {
      state: { ...state, velocity: new Vector3(), omega: new Vector3() },
      status,
    };
  }
  if (state.position.y > PLANE_GROUND_CLEARANCE) return { state, status: 'flying' };

  const nose = bodyToWorld(state.orientation, X_AXIS);
  const right = bodyToWorld(state.orientation, Z_AXIS);
  const pitch = Math.asin(Math.min(1, Math.max(-1, nose.y)));
  const roll = Math.asin(Math.min(1, Math.max(-1, -right.y)));
  const arriving = status === 'flying'; // this is the moment of the touch
  if (
    arriving &&
    (-state.velocity.y > MAX_LANDING_SINK_RATE ||
      Math.abs(pitch) > MAX_LANDING_TILT ||
      Math.abs(roll) > MAX_LANDING_TILT)
  ) {
    return {
      state: {
        ...state,
        position: new Vector3(state.position.x, PLANE_GROUND_CLEARANCE, state.position.z),
        velocity: new Vector3(),
        omega: new Vector3(),
      },
      status: 'crashed',
    };
  }

  // On the wheels: keep the heading, no roll, no nose-down pitch
  const heading = Math.atan2(-nose.z, nose.x);
  const orientation = new Quaternion()
    .setFromAxisAngle(Y_AXIS, heading)
    .multiply(new Quaternion().setFromAxisAngle(Z_AXIS, Math.max(0, pitch)));

  const position = state.position.clone();
  position.y = PLANE_GROUND_CLEARANCE;

  const velocity = state.velocity.clone();
  if (velocity.y < 0) velocity.y = 0;
  const friction = Math.exp(-dt / ROLLING_FRICTION_TIME);
  velocity.x *= friction;
  velocity.z *= friction;

  // The wheels hold the roll; pitch and yaw can still turn the airplane.
  // The pitch rate must not push the nose into the ground.
  const omega = state.omega.clone();
  omega.x = 0;
  if (pitch <= 0 && omega.z < 0) omega.z = 0;

  return { state: { position, velocity, orientation, omega }, status: 'landed' };
}
