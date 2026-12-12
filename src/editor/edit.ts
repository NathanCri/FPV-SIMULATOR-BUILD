import { Vector3 } from 'three';
import { droneProblems } from '../drones/schema';
import type { AirplaneDrone, Drone, QuadDrone, SurfaceSpec } from '../drones/schema';
import type { Part } from '../parts/massProperties';
import { MOTORS } from '../physics/quadcopter';

// The editing operations of the drone editor.
//
// Rules that make them easy to use (and to test):
//   - They NEVER change the drone you give them: they return a new one.
//   - If the result would not be a valid drone, they throw an EditError with a
//     message that can be shown on the screen, and nothing changes.
//   - A part and the things fixed to it move together: when the wing part moves,
//     the two wing halves (surfaces with `attachedTo: "wing"`) move with it.

export class EditError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'EditError';
  }
}

const clonePart = (part: Part): Part => ({ ...part, position: part.position.clone(), size: part.size.clone() });
const cloneSurface = (surface: SurfaceSpec): SurfaceSpec => ({
  ...surface,
  position: surface.position.clone(),
  control: surface.control ? { ...surface.control } : undefined,
});

// A copy that shares nothing with the original (not even the vectors).
export function cloneDrone<T extends Drone>(drone: T): T {
  if (drone.type === 'quad') {
    return { ...drone, parts: drone.parts.map(clonePart) } as T;
  }
  const copy: AirplaneDrone = {
    ...drone,
    parts: drone.parts.map(clonePart),
    surfaces: drone.surfaces.map((surface) => {
      const clone = cloneSurface(surface);
      if (clone.control === undefined) delete clone.control;
      return clone;
    }),
    propulsion: { ...drone.propulsion, position: drone.propulsion.position.clone() },
  };
  return copy as T;
}

// Checks the result of an edit.
function checked<T extends Drone>(drone: T): T {
  const problems = droneProblems(drone);
  if (problems.length > 0) throw new EditError(problems.join('; '));
  return drone;
}

function partAt(drone: Drone, index: number): Part {
  const part = drone.parts[index];
  if (!Number.isInteger(index) || part === undefined) throw new EditError(`There is no part number ${index}`);
  return part;
}

function requirePositive(value: number, what: string): void {
  if (!Number.isFinite(value) || value <= 0) throw new EditError(`${what} must be greater than 0 (it is ${value})`);
}

// The number of the part with this tag (the wing part has the tag "wing").
export function partIndexByTag(drone: Drone, tag: string): number {
  const index = drone.parts.findIndex((part) => part.tag === tag);
  if (index < 0) throw new EditError(`There is no part with the tag "${tag}"`);
  return index;
}

// ---------------------------------------------------------------- any drone

export function setPartMass<T extends Drone>(drone: T, index: number, kg: number): T {
  partAt(drone, index);
  requirePositive(kg, 'The mass');
  const result = cloneDrone(drone);
  (result.parts[index] as Part).mass = kg;
  return checked(result);
}

export function renamePart<T extends Drone>(drone: T, index: number, name: string): T {
  partAt(drone, index);
  if (name.trim() === '') throw new EditError('The name cannot be empty');
  const result = cloneDrone(drone);
  (result.parts[index] as Part).name = name.trim();
  return checked(result);
}

export function setPartSize<T extends Drone>(drone: T, index: number, size: Vector3): T {
  partAt(drone, index);
  const result = cloneDrone(drone);
  (result.parts[index] as Part).size = size.clone();
  return checked(result);
}

// Moves a part, and everything fixed to it, by `delta` (m, design frame).
export function movePart<T extends Drone>(drone: T, index: number, delta: Vector3): T {
  const part = partAt(drone, index);
  const result = cloneDrone(drone);
  (result.parts[index] as Part).position.add(delta);
  if (result.type === 'airplane' && part.tag !== undefined) {
    for (const surface of result.surfaces) {
      if (surface.attachedTo === part.tag) surface.position.add(delta);
    }
    if (result.propulsion.attachedTo === part.tag) result.propulsion.position.add(delta);
  }
  return checked(result);
}

// Same, but you say where the part must be, not how far it goes.
export function setPartPosition<T extends Drone>(drone: T, index: number, position: Vector3): T {
  const part = partAt(drone, index);
  return movePart(drone, index, position.clone().sub(part.position));
}

export function addPart<T extends Drone>(drone: T, part: Part): T {
  const result = cloneDrone(drone);
  result.parts.push(clonePart(part));
  return checked(result);
}

export function removePart<T extends Drone>(drone: T, index: number): T {
  const part = partAt(drone, index);
  if (part.tag !== undefined) {
    if (drone.type === 'quad' && /^motor[1-4]$/.test(part.tag)) {
      throw new EditError(`"${part.name}" is a motor: a quad needs its 4 motors`);
    }
    if (drone.type === 'airplane') {
      const fixed = drone.surfaces.filter((surface) => surface.attachedTo === part.tag).map((s) => s.name);
      if (drone.propulsion.attachedTo === part.tag) fixed.push('the motor');
      if (fixed.length > 0) {
        throw new EditError(`"${part.name}" cannot be removed: ${fixed.join(', ')} ${fixed.length > 1 ? 'are' : 'is'} fixed to it`);
      }
    }
  }
  const result = cloneDrone(drone);
  result.parts.splice(index, 1);
  return checked(result);
}

// ---------------------------------------------------------------- airplane

function surfacesOf(drone: AirplaneDrone, tag: string): SurfaceSpec[] {
  const group = drone.surfaces.filter((surface) => surface.attachedTo === tag);
  if (group.length === 0) throw new EditError(`There is no surface fixed to the part "${tag}"`);
  return group;
}

// The angle of the surfaces fixed to the part with this tag (for example "tail":
// the tail incidence is what sets the speed of the airplane).
export function setIncidence(drone: AirplaneDrone, tag: string, degrees: number): AirplaneDrone {
  surfacesOf(drone, tag);
  const result = cloneDrone(drone);
  for (const surface of surfacesOf(result, tag)) surface.incidenceDeg = degrees;
  return checked(result);
}

export interface SurfaceSize {
  spanM?: number; // m, the whole span (for the wing, both halves)
  chordM?: number; // m
  scaleMass?: boolean; // true (default): the mass of the part grows with the area
}

// Changes the span and/or the chord of a wing, the tail or the fin. The part
// follows: its box gets the new size and (by default) its mass grows with the
// area, because a bigger wing is a heavier wing. The aspect ratio is span/chord.
// The wing halves stay symmetric: each one is at a quarter of the span.
export function resizeSurface(drone: AirplaneDrone, tag: string, size: SurfaceSize): AirplaneDrone {
  const group = surfacesOf(drone, tag);
  if (group.length > 2) throw new EditError(`Too many surfaces are fixed to "${tag}"`);
  const oldSpan = group.reduce((sum, surface) => sum + surface.span, 0);
  const oldArea = group.reduce((sum, surface) => sum + surface.area, 0);
  const span = size.spanM ?? oldSpan;
  const chord = size.chordM ?? oldArea / oldSpan;
  requirePositive(span, 'The span');
  requirePositive(chord, 'The chord');

  const result = cloneDrone(drone);
  const halves = surfacesOf(result, tag);
  for (const surface of halves) {
    surface.span = span / halves.length;
    surface.area = chord * surface.span;
    surface.aspectRatio = span / chord;
    if (halves.length === 2 && surface.orientation === 'horizontal') {
      if (surface.position.z === 0) throw new EditError('The two halves of a wing must be one on each side');
      surface.position.z = Math.sign(surface.position.z) * (span / 4);
    }
  }
  const part = result.parts[partIndexByTag(result, tag)] as Part;
  part.size.x = chord;
  if (halves[0]?.orientation === 'vertical') part.size.y = span;
  else part.size.z = span;
  if (size.scaleMass ?? true) part.mass *= (chord * span) / oldArea;
  return checked(result);
}

// ---- tail types

export type TailType = 'conventional' | 't-tail' | 'canard';

const TAIL_BEHIND_WING = 0.58; // m, conventional and T tail: this far behind the wing
const CANARD_AHEAD_OF_WING = 0.32; // m, canard: this far in front of the wing
const REAR_TAIL_INCIDENCE = -4; // deg
const CANARD_INCIDENCE = 7; // deg: a canard works at a higher angle than the wing
const CANARD_BATTERY_SHIFT = 0.1; // m, the battery goes forward to balance the plane

// Which tail does the airplane have? Looks at where the tail is compared to the
// wing and the fin. 'custom' if the drone has no "wing" or "tail" part.
export function detectTailType(drone: AirplaneDrone): TailType | 'custom' {
  const wing = drone.parts.find((part) => part.tag === 'wing');
  const tail = drone.parts.find((part) => part.tag === 'tail');
  if (!wing || !tail) return 'custom';
  if (tail.position.x > wing.position.x) return 'canard';
  return tail.position.y - wing.position.y > 0.05 ? 't-tail' : 'conventional';
}

// Changes the kind of tail:
//   conventional: the small horizontal surface behind the wing (the standard).
//   t-tail: the same, on top of the fin. In this model the height changes almost
//     nothing (there is no wake of the wing), it is only the shape.
//   canard: the small surface goes IN FRONT of the wing, with a higher angle. The
//     elevator effect changes sign (the canard must push UP to raise the nose) and
//     the battery moves 10 cm forward, because the tail was weight at the back.
// Changing from canard to another type moves the battery back.
export function setTailType(drone: AirplaneDrone, type: TailType): AirplaneDrone {
  const from = detectTailType(drone);
  if (from === 'custom') throw new EditError('The airplane needs a "wing" part and a "tail" part to change the tail type');
  const result = cloneDrone(drone);
  const wing = result.parts[partIndexByTag(result, 'wing')] as Part;
  const tail = result.parts[partIndexByTag(result, 'tail')] as Part;

  let targetY = wing.position.y;
  if (type === 't-tail') {
    const fin = result.surfaces.find((surface) => surface.attachedTo === 'fin');
    if (!fin) throw new EditError('A T-tail needs a vertical fin to sit on');
    targetY = fin.position.y + fin.span / 2; // the top of the fin
  }
  const targetX = wing.position.x + (type === 'canard' ? CANARD_AHEAD_OF_WING : -TAIL_BEHIND_WING);
  const delta = new Vector3(targetX - tail.position.x, targetY - tail.position.y, 0);

  tail.position.add(delta);
  for (const surface of result.surfaces) {
    if (surface.attachedTo !== 'tail') continue;
    surface.position.add(delta);
    surface.incidenceDeg = type === 'canard' ? CANARD_INCIDENCE : REAR_TAIL_INCIDENCE;
    if (surface.control?.channel === 'elevator') {
      // stick back must always raise the nose: a tail behind pushes DOWN, a canard pushes UP
      surface.control.effectDeg = (type === 'canard' ? 1 : -1) * Math.abs(surface.control.effectDeg);
    }
  }

  const wasCanard = from === 'canard';
  const battery = result.parts.find((part) => part.tag === 'battery');
  if (battery && wasCanard !== (type === 'canard')) {
    battery.position.x += type === 'canard' ? CANARD_BATTERY_SHIFT : -CANARD_BATTERY_SHIFT;
  }
  return checked(result);
}

export function setStaticThrust(drone: AirplaneDrone, newtons: number): AirplaneDrone {
  requirePositive(newtons, 'The thrust');
  const result = cloneDrone(drone);
  result.propulsion.staticThrust = newtons;
  return checked(result);
}

// -------------------------------------------------------------------- quad

// The distance from the center to each motor. The 4 motors keep the X shape
// around the middle of the 4 motors. (The frame part does not change.)
export function setQuadArmLength(drone: QuadDrone, armM: number): QuadDrone {
  requirePositive(armM, 'The arm length');
  const result = cloneDrone(drone);
  const motors = MOTORS.map((_, i) => result.parts[partIndexByTag(result, `motor${i + 1}`)] as Part);
  const center = new Vector3();
  for (const motor of motors) center.add(motor.position);
  center.divideScalar(motors.length);
  const offset = armM * Math.SQRT1_2;
  motors.forEach((motor, i) => {
    const place = MOTORS[i] as (typeof MOTORS)[number];
    motor.position.x = center.x + place.x * offset;
    motor.position.z = center.z + place.z * offset;
  });
  return checked(result);
}
