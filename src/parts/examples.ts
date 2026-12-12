import { Vector3 } from 'three';
import type { Part } from './massProperties';

const v = (x: number, y: number, z: number): Vector3 => new Vector3(x, y, z);

// The 5 inch racing quad as a list of parts. Origin: the center of the frame.
// The total is 0.6 kg, like the single number we used before.
export function createRacingQuadParts(): Part[] {
  const arm = 0.125 * Math.SQRT1_2; // each motor is at (±arm, ±arm) from the center
  const motor = (name: string, tag: string, x: number, z: number): Part => ({
    name,
    tag,
    mass: 0.04, // motor + propeller
    position: v(x * arm, 0.012, z * arm),
    size: v(0.03, 0.03, 0.03),
  });
  return [
    { name: 'carbon frame', mass: 0.11, position: v(0, 0, 0), size: v(0.25, 0.006, 0.25) },
    motor('motor M1 (front left)', 'motor1', +1, -1),
    motor('motor M2 (front right)', 'motor2', +1, +1),
    motor('motor M3 (back right)', 'motor3', -1, +1),
    motor('motor M4 (back left)', 'motor4', -1, -1),
    { name: 'battery 4S 1300 mAh', mass: 0.18, position: v(-0.005, 0.03, 0), size: v(0.075, 0.03, 0.035) },
    { name: 'flight controller + ESC', mass: 0.04, position: v(0, 0.015, 0), size: v(0.036, 0.02, 0.036) },
    { name: 'camera + video transmitter', mass: 0.045, position: v(0.07, 0.025, 0), size: v(0.03, 0.03, 0.03) },
    { name: 'receiver + antennas', mass: 0.02, position: v(-0.04, 0.012, 0), size: v(0.03, 0.01, 0.03) },
    { name: 'screws, wires, straps', mass: 0.045, position: v(0, 0.005, 0), size: v(0.2, 0.02, 0.2) },
  ];
}

// The 1 m trainer airplane as a list of parts. Origin: the center of mass of the
// airplane that the physics already uses (the wing is 2 cm behind it).
export function createTrainerPlaneParts(): Part[] {
  return [
    { name: 'wing (foam, 1.2 m)', mass: 0.25, position: v(-0.02, 0, 0), size: v(0.2, 0.015, 1.2) },
    { name: 'fuselage', mass: 0.2, position: v(-0.1, 0, 0), size: v(0.8, 0.09, 0.09) },
    { name: 'horizontal tail', mass: 0.03, position: v(-0.6, 0, 0), size: v(0.1, 0.005, 0.4) },
    { name: 'vertical fin', mass: 0.02, position: v(-0.6, 0.06, 0), size: v(0.1, 0.2, 0.005) },
    { name: 'motor + propeller', mass: 0.12, position: v(0.4, 0, 0), size: v(0.08, 0.04, 0.04) },
    { name: 'battery 3S 2200 mAh', mass: 0.19, position: v(0.0, -0.02, 0), size: v(0.1, 0.03, 0.035) },
    { name: 'speed controller', mass: 0.04, position: v(0.12, 0.01, 0), size: v(0.05, 0.02, 0.03) },
    { name: 'receiver + 4 servos', mass: 0.07, position: v(-0.05, 0, 0), size: v(0.08, 0.03, 0.05) },
    { name: 'landing gear + wheels', mass: 0.07, position: v(0.08, -0.07, 0), size: v(0.05, 0.08, 0.24) },
    { name: 'wires, glue, hardware', mass: 0.01, position: v(0, 0, 0), size: v(0.3, 0.02, 0.02) },
  ];
}
