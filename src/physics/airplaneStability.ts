import { Vector3 } from 'three';
import { aerodynamics } from './airplane';
import type { AirplaneParams } from './airplane';

// Is the airplane STABLE in pitch? If the nose goes up, does the airplane push
// it back down by itself?
//
// The answer depends on where the center of mass (CG) is compared to the
// NEUTRAL POINT of the airplane: the place where a change in the angle of attack
// changes the lift without changing the pitching moment.
//   CG in front of the neutral point -> stable (the tail wins)
//   CG behind the neutral point      -> unstable (it flips)
// The distance between them, divided by the wing chord, is the STATIC MARGIN.
// Model airplanes usually have 5% to 15%.

const REFERENCE_ALPHA = (3 * Math.PI) / 180; // rad: any normal flight angle works
const STEP = (0.5 * Math.PI) / 180;

function forcesAt(plane: AirplaneParams, alpha: number) {
  const velocity = new Vector3(Math.cos(alpha), -Math.sin(alpha), 0); // 1 m/s: only the shape matters
  return aerodynamics(plane, velocity, new Vector3());
}

// x of the neutral point, measured from the center of mass (negative = behind it).
export function neutralPointOffset(plane: AirplaneParams): number {
  const up = forcesAt(plane, REFERENCE_ALPHA + STEP);
  const down = forcesAt(plane, REFERENCE_ALPHA - STEP);
  const momentSlope = (up.torque.z - down.torque.z) / (2 * STEP); // pitching moment per rad
  const liftSlope = (up.force.y - down.force.y) / (2 * STEP); // normal force per rad
  // Moving the reference point by d changes the moment slope by -d * liftSlope.
  // The neutral point is where the slope is zero.
  return momentSlope / liftSlope;
}

// The static margin as a fraction of the wing chord (0.2 = 20%). Negative = unstable.
export function staticMargin(plane: AirplaneParams, chord: number): number {
  return -neutralPointOffset(plane) / chord;
}
