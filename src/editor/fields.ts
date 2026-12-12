import type { AirplaneDrone, QuadDrone } from '../drones/schema';
import { MOTORS } from '../physics/quadcopter';
import { kgToLb, lbToKg } from '../units';

// Small pure helpers for the screen of the editor: units and the numbers of the
// wing, the tail and the arms, in the form the fields show them.

export type MassUnit = 'kg' | 'lb';

export const massToDisplay = (kg: number, unit: MassUnit): number => (unit === 'kg' ? kg : kgToLb(kg));
export const massFromDisplay = (value: number, unit: MassUnit): number => (unit === 'kg' ? value : lbToKg(value));
export const otherUnit = (unit: MassUnit): MassUnit => (unit === 'kg' ? 'lb' : 'kg');

// "0.397" for the field, rounded so the field does not show 0.18000000001
export function formatNumber(value: number, decimals: number): string {
  return String(Number(value.toFixed(decimals)));
}

export const metersToCm = (m: number): number => m * 100;
export const cmToMeters = (cm: number): number => cm / 100;

export interface SurfaceGroup {
  tag: string;
  label: string;
  spanM: number; // the whole span (the wing: both halves)
  chordM: number;
  incidenceDeg: number;
  hasIncidence: boolean; // the fin has no incidence field
}

const GROUPS = [
  { tag: 'wing', label: 'Wing', hasIncidence: true },
  { tag: 'tail', label: 'Horizontal tail', hasIncidence: true },
  { tag: 'fin', label: 'Vertical fin', hasIncidence: false },
] as const;

// The groups of surfaces the drone has (wing, tail, fin), with their numbers.
export function surfaceGroups(drone: AirplaneDrone): SurfaceGroup[] {
  const result: SurfaceGroup[] = [];
  for (const group of GROUPS) {
    const surfaces = drone.surfaces.filter((surface) => surface.attachedTo === group.tag);
    if (surfaces.length === 0) continue;
    const span = surfaces.reduce((sum, surface) => sum + surface.span, 0);
    const area = surfaces.reduce((sum, surface) => sum + surface.area, 0);
    result.push({
      tag: group.tag,
      label: group.label,
      spanM: span,
      chordM: area / span,
      incidenceDeg: (surfaces[0] as (typeof surfaces)[number]).incidenceDeg,
      hasIncidence: group.hasIncidence,
    });
  }
  return result;
}

// The arm of the quad: the distance from the middle of the 4 motors to each one.
export function quadArmLength(drone: QuadDrone): number {
  const motors = MOTORS.map((_, i) => drone.parts.find((part) => part.tag === `motor${i + 1}`));
  const found = motors.filter((part) => part !== undefined);
  if (found.length === 0) return 0;
  const cx = found.reduce((sum, part) => sum + part.position.x, 0) / found.length;
  const cz = found.reduce((sum, part) => sum + part.position.z, 0) / found.length;
  return found.reduce((sum, part) => sum + Math.hypot(part.position.x - cx, part.position.z - cz), 0) / found.length;
}

export const TAIL_TYPE_NOTES: Record<string, string> = {
  conventional: 'Tail behind the wing (the standard).',
  't-tail': 'Tail on top of the fin. In this model the height changes almost nothing: it is the shape.',
  canard: 'Small wing IN FRONT of the main wing. The battery goes 10 cm forward to keep the balance; pulling back makes the canard push UP.',
  custom: 'This airplane has no "wing" and "tail" parts, so the tail type cannot be changed.',
};
