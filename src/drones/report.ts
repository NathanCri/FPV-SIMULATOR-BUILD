import { airplaneParamsFromDrone } from '../parts/build';
import { partsReport } from '../parts/report';
import { staticMargin } from '../physics/airplaneStability';
import type { AirplaneDrone, Drone } from './schema';

// What the "parts" panel shows for a drone.

export function stabilityLabel(margin: number): string {
  if (margin < 0) return 'UNSTABLE: it will flip';
  if (margin < 0.05) return 'barely stable';
  return 'stable';
}

// Main wing chord: area / span of the biggest surface (the wing).
export function mainChord(drone: AirplaneDrone): number {
  const wing = drone.surfaces.reduce((best, surface) => (surface.area > best.area ? surface : best));
  return wing.area / wing.span;
}

export function droneReport(drone: Drone): string[] {
  const lines = [drone.name, '', ...partsReport(drone.parts)];
  if (drone.type === 'airplane') {
    const margin = staticMargin(airplaneParamsFromDrone(drone), mainChord(drone));
    lines.push(`Static margin: ${(margin * 100).toFixed(0)}% (${stabilityLabel(margin)})`);
  }
  return lines;
}
