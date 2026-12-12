import { Vector3 } from 'three';
import { GROUND_CLEARANCE } from '../physics/ground';
import { bodyToWorld } from '../physics/rotation';
import type { QuadState } from '../physics/quadcopter';

// Everything the pilot wants to read, in SI units (m, m/s, rad).
// Conversions to other units only happen when the values are shown.
export interface FlightData {
  altitude: number; // m above the ground
  speed: number; // m/s, total speed
  groundSpeed: number; // m/s, horizontal speed
  climbRate: number; // m/s, positive = going up
  roll: number; // rad, positive = right side down
  pitch: number; // rad, positive = nose up
  heading: number; // rad, 0 = world +x, positive = turning left (seen from above)
  throttle: number; // 0..1, average motor speed / maximum motor speed
}

const BODY_X = new Vector3(1, 0, 0);
const BODY_Z = new Vector3(0, 0, 1);

const clampUnit = (value: number): number => Math.min(1, Math.max(-1, value));

export function flightData(
  state: QuadState,
  motorSpeeds: readonly number[],
  maxMotorSpeed: number,
  groundOffset = GROUND_CLEARANCE, // m, height of the center of mass when on the ground
): FlightData {
  const nose = bodyToWorld(state.orientation, BODY_X);
  const right = bodyToWorld(state.orientation, BODY_Z);
  const motorAverage =
    motorSpeeds.reduce((sum, value) => sum + value, 0) / Math.max(1, motorSpeeds.length);
  return {
    altitude: state.position.y - groundOffset,
    speed: state.velocity.length(),
    groundSpeed: Math.hypot(state.velocity.x, state.velocity.z),
    climbRate: state.velocity.y,
    roll: Math.asin(clampUnit(-right.y)),
    pitch: Math.asin(clampUnit(nose.y)),
    heading: Math.atan2(-nose.z, nose.x),
    throttle: motorAverage / maxMotorSpeed,
  };
}
