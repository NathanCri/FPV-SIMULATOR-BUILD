import { loadRacingQuad, loadTrainerPlane } from '../drones/library';
import type { Part } from './massProperties';

// The parts of the standard drones. They are NOT written here: they come from
// the JSON files in src/drones (racing-quad.json and trainer-plane.json).

// The 5 inch racing quad. Origin: the center of the frame. About 0.6 kg.
export function createRacingQuadParts(): Part[] {
  return loadRacingQuad().parts;
}

// The 1 m trainer airplane. Origin: the center of mass of the airplane that the
// physics used before the parts existed (the wing is 2 cm behind it).
export function createTrainerPlaneParts(): Part[] {
  return loadTrainerPlane().parts;
}
