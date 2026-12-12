import { parseDrone } from './schema';
import type { AirplaneDrone, Drone, QuadDrone } from './schema';
import racingQuadFile from './racing-quad.json';
import trainerPlaneFile from './trainer-plane.json';

// The standard drones. Each one is a JSON file in this folder: edit the file
// and the drone changes. Every call reads the file again, so the caller gets
// its own copy and can change it freely (the editor does that).

export function loadRacingQuad(): QuadDrone {
  const drone = parseDrone(racingQuadFile);
  if (drone.type !== 'quad') throw new Error('racing-quad.json must have the type "quad"');
  return drone;
}

export function loadTrainerPlane(): AirplaneDrone {
  const drone = parseDrone(trainerPlaneFile);
  if (drone.type !== 'airplane') throw new Error('trainer-plane.json must have the type "airplane"');
  return drone;
}

export function loadStandardDrones(): Drone[] {
  return [loadRacingQuad(), loadTrainerPlane()];
}

// The standard drone of each type (for the "back to standard" button of the editor).
export function loadStandardDrone(type: Drone['type']): Drone {
  return type === 'quad' ? loadRacingQuad() : loadTrainerPlane();
}
