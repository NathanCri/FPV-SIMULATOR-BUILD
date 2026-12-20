import { Vector3 } from 'three';
import type { Quaternion } from 'three';
import { MOTORS } from './quadcopter';
import type { QuadParams } from './quadcopter';

// GROUND EFFECT: close to the ground, a propeller pushes more with the same
// power. The air it throws down hits the ground, piles up under the propeller
// and the propeller does not have to work as hard to push it.
//
// Cheeseman and Bennett (1955), for a rotor of radius R whose disk is at the
// height z above the ground:
//
//     thrust(z) / thrust(far away) = 1 / (1 - (R / (4·z))²)
//
// A 5 inch propeller (R = 63.5 mm) gains 7 to 9 % sitting on its landing gear,
// 2 % at two radii of height, and nothing worth measuring above half a meter.

// Radius of the propellers when the drone does not say (5 inch, 127 mm of diameter)
export const DEFAULT_PROPELLER_RADIUS = 0.0635; // m
// How high the propeller disk is above the center of mass (the motors sit on top of the arms)
export const ROTOR_HEIGHT = 0.03; // m
// Closest the formula is used: it explodes at z = R/4, the real propeller does not
const MIN_HEIGHT_IN_RADII = 0.6;
// Forward speed (relative to the air) at which the effect is half gone: the
// propeller leaves its own cushion of air behind
export const GROUND_EFFECT_FADE_SPEED = 3; // m/s
// If the propeller points this little to the ground, there is no cushion
const MIN_FACING = 0.1;

// The factor (>= 1) by which the thrust of one propeller grows.
//   height: of the propeller disk above the ground (m)
//   radius: of the propeller (m)
//   facing: how much its air goes straight down (1 = vertical, 0 = sideways, <0 = up)
//   airspeed: horizontal speed relative to the air (m/s)
export function groundEffectFactor(height: number, radius: number, facing = 1, airspeed = 0): number {
  if (facing <= MIN_FACING) return 1;
  // The distance along the axis of the propeller, not straight down
  const z = Math.max(height / facing, MIN_HEIGHT_IN_RADII * radius);
  const ratio = radius / (4 * z);
  const full = 1 / (1 - ratio * ratio);
  const fade = 1 / (1 + (airspeed / GROUND_EFFECT_FADE_SPEED) ** 2);
  return 1 + (full - 1) * fade;
}

// The factor of each of the four propellers for the quad in this position.
// Each one has its own height, so a tilted quad has more thrust on the side
// that is closer to the ground: it tends to roll away from the ground.
export function rotorGroundGains(
  params: QuadParams,
  position: Vector3,
  orientation: Quaternion,
  velocity: Vector3,
  wind?: Vector3,
): number[] {
  if (params.groundEffect === false) return MOTORS.map(() => 1);
  const radius = params.propellerRadius ?? DEFAULT_PROPELLER_RADIUS;
  const offset = params.armLength * Math.SQRT1_2;
  const up = new Vector3(0, 1, 0).applyQuaternion(orientation); // where the propellers push
  const relative = wind ? velocity.clone().sub(wind) : velocity;
  const airspeed = Math.hypot(relative.x, relative.z);

  return MOTORS.map((motor, i) => {
    const place = params.motorPositions?.[i];
    const local = place ? place.clone() : new Vector3(motor.x * offset, 0, motor.z * offset);
    const height = position.y + local.applyQuaternion(orientation).y + ROTOR_HEIGHT * up.y;
    return groundEffectFactor(height, radius, up.y, airspeed);
  });
}
