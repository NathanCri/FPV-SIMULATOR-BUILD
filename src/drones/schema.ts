import { Vector3 } from 'three';
import type { Part } from '../parts/massProperties';
import type { ControlChannel } from '../physics/airplane';
import { MOTOR_COUNT } from '../physics/quadcopter';
import { lbToKg } from '../units';

// A drone file (JSON). It is what you edit by hand and what the editor saves.
//
//   - Every number with a unit has the unit in its name: positionM (meters),
//     areaM2, staticThrustN, incidenceDeg... The mass is the only exception: it is
//     an object, { "kg": 0.11 } or { "lb": 0.24 } (exactly one of them).
//   - Positions are [x, y, z] = [forward, up, right] in the design frame.
//   - The loader checks EVERYTHING and reports all the problems at once, with the
//     place of each one ("parts[3].mass: ..."). Unknown fields are errors too, so
//     a typo does not silently become a default value.

export const DRONE_FORMAT_VERSION = 1;

export type SurfaceOrientation = 'horizontal' | 'vertical';

// A flat aerodynamic surface: half a wing, the horizontal tail or the fin.
export interface SurfaceSpec {
  name: string;
  orientation: SurfaceOrientation; // horizontal = gives lift up/down, vertical = gives side force
  position: Vector3; // m, design frame: where the force is applied
  area: number; // m²
  span: number; // m, length along the surface (only for drawing and the aspect ratio)
  aspectRatio: number; // of the WHOLE wing this surface belongs to (span² / area)
  incidenceDeg: number; // + = front edge up
  dihedralDeg: number; // horizontal only: the tip is higher than the root (needs z != 0)
  // Tag of the part this surface is fixed to (the wing part for the wing halves).
  // The editor moves the surface together with that part.
  attachedTo?: string;
  control?: { channel: ControlChannel; effectDeg: number };
}

export interface PropulsionSpec {
  position: Vector3; // m, design frame
  staticThrust: number; // N at full throttle, plane stopped
  zeroThrustSpeed: number; // m/s, airspeed where the thrust is 0 at full throttle
  attachedTo?: string; // tag of the part this motor is fixed to (it moves with it)
}

export interface QuadDrone {
  type: 'quad';
  name: string;
  parts: Part[];
  thrustCoeff: number; // N per (rad/s)²
  torqueCoeff: number; // N·m per (rad/s)²
  linearDrag: number; // N per (m/s)
  quadraticDrag: number; // N per (m/s)²
}

export interface AirplaneDrone {
  type: 'airplane';
  name: string;
  parts: Part[];
  surfaces: SurfaceSpec[];
  fuselageDragArea: number; // m²
  propulsion: PropulsionSpec;
}

export type Drone = QuadDrone | AirplaneDrone;

// Thrown when a file is not a valid drone. `problems` lists every problem found.
export class DroneFileError extends Error {
  readonly problems: string[];
  constructor(problems: string[]) {
    super(`Invalid drone file:\n- ${problems.join('\n- ')}`);
    this.name = 'DroneFileError';
    this.problems = problems;
  }
}

// ------------------------------------------------------------------- reading

type Json = Record<string, unknown>;

const CHANNELS: readonly ControlChannel[] = ['elevator', 'aileron', 'rudder'];
const ORIENTATIONS: readonly SurfaceOrientation[] = ['horizontal', 'vertical'];

function isObject(value: unknown): value is Json {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

const join = (path: string, key: string): string => (path ? `${path}.${key}` : key);

// Number of edits to turn `a` into `b` (to suggest the right name for a typo).
function distance(a: string, b: string): number {
  let previous = Array.from({ length: b.length + 1 }, (_, j) => j);
  for (let i = 1; i <= a.length; i++) {
    const row = [i];
    for (let j = 1; j <= b.length; j++) {
      const cost = a[i - 1] === b[j - 1] ? 0 : 1;
      row.push(Math.min((previous[j] as number) + 1, (row[j - 1] as number) + 1, (previous[j - 1] as number) + cost));
    }
    previous = row;
  }
  return previous[b.length] as number;
}

function checkKeys(object: Json, allowed: readonly string[], path: string, problems: string[]): void {
  for (const key of Object.keys(object)) {
    if (allowed.includes(key)) continue;
    const near = allowed.find((name) => distance(key.toLowerCase(), name.toLowerCase()) <= 2);
    const hint = near ? ` (did you mean "${near}"?)` : '';
    problems.push(`${join(path, key)}: unknown field${hint}`);
  }
}

function readObject(value: unknown, path: string, problems: string[]): Json {
  if (isObject(value)) return value;
  problems.push(`${path}: must be an object`);
  return {};
}

function readString(object: Json, key: string, path: string, problems: string[]): string {
  const value = object[key];
  if (typeof value === 'string' && value.trim() !== '') return value;
  problems.push(`${join(path, key)}: must be a non-empty text`);
  return '';
}

interface NumberRule {
  min?: number;
  max?: number;
  minExclusive?: boolean; // true: the value must be greater than min, not equal
  fallback?: number; // if present, the field is optional and this is its default
}

function readNumber(object: Json, key: string, path: string, problems: string[], rule: NumberRule = {}): number {
  const where = join(path, key);
  const value = object[key];
  if (value === undefined && rule.fallback !== undefined) return rule.fallback;
  const failure = rule.minExclusive ? 'greater than' : 'at least';
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    problems.push(`${where}: must be a number`);
  } else if (rule.min !== undefined && (rule.minExclusive ? value <= rule.min : value < rule.min)) {
    problems.push(`${where}: must be ${failure} ${rule.min} (it is ${value})`);
  } else if (rule.max !== undefined && value > rule.max) {
    problems.push(`${where}: must be at most ${rule.max} (it is ${value})`);
  } else {
    return value;
  }
  return rule.fallback ?? rule.min ?? 0;
}

function readVector(object: Json, key: string, path: string, problems: string[], min?: number): Vector3 {
  const where = join(path, key);
  const value = object[key];
  const valid =
    Array.isArray(value) && value.length === 3 && value.every((n) => typeof n === 'number' && Number.isFinite(n));
  if (!valid) {
    problems.push(`${where}: must be a list of 3 numbers [x, y, z] (forward, up, right)`);
    return new Vector3();
  }
  const [x, y, z] = value as number[];
  if (min !== undefined && [x, y, z].some((n) => (n as number) < min)) {
    problems.push(`${where}: no number can be below ${min}`);
  }
  return new Vector3(x, y, z);
}

function readMass(part: Json, path: string, problems: string[]): number {
  const where = join(path, 'mass');
  const raw = part.mass;
  if (!isObject(raw)) {
    problems.push(`${where}: must be like { "kg": 0.11 } or { "lb": 0.24 }`);
    return 1;
  }
  checkKeys(raw, ['kg', 'lb'], where, problems);
  const hasKg = 'kg' in raw;
  const hasLb = 'lb' in raw;
  if (hasKg === hasLb) {
    problems.push(`${where}: give exactly one of "kg" or "lb"`);
    return 1;
  }
  const rule = { min: 0, minExclusive: true, fallback: 1 };
  return hasKg ? readNumber(raw, 'kg', where, problems, rule) : lbToKg(readNumber(raw, 'lb', where, problems, rule));
}

function readPart(value: unknown, path: string, problems: string[]): Part {
  const part = readObject(value, path, problems);
  checkKeys(part, ['name', 'tag', 'mass', 'positionM', 'sizeM'], path, problems);
  const result: Part = {
    name: readString(part, 'name', path, problems),
    mass: readMass(part, path, problems),
    position: readVector(part, 'positionM', path, problems),
    size: readVector(part, 'sizeM', path, problems, 0),
  };
  if (part.tag !== undefined) result.tag = readString(part, 'tag', path, problems);
  return result;
}

function readParts(root: Json, problems: string[]): Part[] {
  const raw = root.parts;
  if (!Array.isArray(raw) || raw.length === 0) {
    problems.push('parts: must be a list with at least one part');
    return [];
  }
  const parts = raw.map((item, index) => readPart(item, `parts[${index}]`, problems));
  const seen = new Set<string>();
  for (const part of parts) {
    if (part.tag === undefined) continue;
    if (seen.has(part.tag)) problems.push(`parts: the tag "${part.tag}" is used twice`);
    seen.add(part.tag);
  }
  return parts;
}

function readSurface(value: unknown, path: string, problems: string[]): SurfaceSpec {
  const raw = readObject(value, path, problems);
  checkKeys(
    raw,
    ['name', 'orientation', 'positionM', 'areaM2', 'spanM', 'aspectRatio', 'incidenceDeg', 'dihedralDeg', 'attachedTo', 'control'],
    path,
    problems,
  );
  const orientationText = raw.orientation;
  const orientation = ORIENTATIONS.find((name) => name === orientationText);
  if (!orientation) problems.push(`${join(path, 'orientation')}: must be "horizontal" or "vertical"`);
  const position = readVector(raw, 'positionM', path, problems);
  const surface: SurfaceSpec = {
    name: readString(raw, 'name', path, problems),
    orientation: orientation ?? 'horizontal',
    position,
    area: readNumber(raw, 'areaM2', path, problems, { min: 0, minExclusive: true, fallback: 0.01 }),
    span: readNumber(raw, 'spanM', path, problems, { min: 0, minExclusive: true, fallback: 0.1 }),
    aspectRatio: readNumber(raw, 'aspectRatio', path, problems, { min: 0.5, max: 30, fallback: 4 }),
    incidenceDeg: readNumber(raw, 'incidenceDeg', path, problems, { min: -30, max: 30, fallback: 0 }),
    dihedralDeg: readNumber(raw, 'dihedralDeg', path, problems, { min: -45, max: 45, fallback: 0 }),
  };
  if (raw.attachedTo !== undefined) surface.attachedTo = readString(raw, 'attachedTo', path, problems);
  if (surface.dihedralDeg !== 0) {
    if (orientation === 'vertical') {
      problems.push(`${join(path, 'dihedralDeg')}: only horizontal surfaces can have dihedral`);
    } else if (position.z === 0) {
      problems.push(`${join(path, 'dihedralDeg')}: dihedral needs the surface to be on one side (positionM z is not 0)`);
    }
  }
  if (raw.control !== undefined) {
    const where = join(path, 'control');
    const control = readObject(raw.control, where, problems);
    checkKeys(control, ['channel', 'effectDeg'], where, problems);
    const channel = CHANNELS.find((name) => name === control.channel);
    if (!channel) problems.push(`${join(where, 'channel')}: must be "elevator", "aileron" or "rudder"`);
    surface.control = {
      channel: channel ?? 'elevator',
      effectDeg: readNumber(control, 'effectDeg', where, problems, { min: -45, max: 45 }),
    };
  }
  return surface;
}

function readQuad(root: Json, name: string, parts: Part[], problems: string[]): QuadDrone {
  checkKeys(root, ['formatVersion', 'type', 'name', 'parts', 'motors', 'airDrag'], '', problems);
  for (let i = 1; i <= MOTOR_COUNT; i++) {
    const count = parts.filter((part) => part.tag === `motor${i}`).length;
    if (count !== 1) problems.push(`parts: the quad needs exactly one part with the tag "motor${i}" (found ${count})`);
  }
  const motors = readObject(root.motors, 'motors', problems);
  checkKeys(motors, ['thrustCoeff', 'torqueCoeff'], 'motors', problems);
  const drag = readObject(root.airDrag, 'airDrag', problems);
  checkKeys(drag, ['linear', 'quadratic'], 'airDrag', problems);
  return {
    type: 'quad',
    name,
    parts,
    thrustCoeff: readNumber(motors, 'thrustCoeff', 'motors', problems, { min: 0, minExclusive: true, fallback: 1e-6 }),
    torqueCoeff: readNumber(motors, 'torqueCoeff', 'motors', problems, { min: 0, minExclusive: true, fallback: 1e-8 }),
    linearDrag: readNumber(drag, 'linear', 'airDrag', problems, { min: 0 }),
    quadraticDrag: readNumber(drag, 'quadratic', 'airDrag', problems, { min: 0 }),
  };
}

function readAirplane(root: Json, name: string, parts: Part[], problems: string[]): AirplaneDrone {
  checkKeys(root, ['formatVersion', 'type', 'name', 'parts', 'surfaces', 'fuselageDragAreaM2', 'propulsion'], '', problems);
  const rawSurfaces = root.surfaces;
  let surfaces: SurfaceSpec[] = [];
  if (!Array.isArray(rawSurfaces) || rawSurfaces.length === 0) {
    problems.push('surfaces: must be a list with at least one surface');
  } else {
    surfaces = rawSurfaces.map((item, index) => readSurface(item, `surfaces[${index}]`, problems));
  }
  const raw = readObject(root.propulsion, 'propulsion', problems);
  checkKeys(raw, ['positionM', 'staticThrustN', 'zeroThrustSpeedMs', 'attachedTo'], 'propulsion', problems);
  const propulsion: PropulsionSpec = {
    position: readVector(raw, 'positionM', 'propulsion', problems),
    staticThrust: readNumber(raw, 'staticThrustN', 'propulsion', problems, { min: 0, minExclusive: true, fallback: 1 }),
    zeroThrustSpeed: readNumber(raw, 'zeroThrustSpeedMs', 'propulsion', problems, { min: 0, minExclusive: true, fallback: 1 }),
  };
  if (raw.attachedTo !== undefined) propulsion.attachedTo = readString(raw, 'attachedTo', 'propulsion', problems);
  const tags = new Set(parts.map((part) => part.tag));
  surfaces.forEach((surface, index) => {
    if (surface.attachedTo !== undefined && !tags.has(surface.attachedTo)) {
      problems.push(`surfaces[${index}].attachedTo: there is no part with the tag "${surface.attachedTo}"`);
    }
  });
  if (propulsion.attachedTo !== undefined && !tags.has(propulsion.attachedTo)) {
    problems.push(`propulsion.attachedTo: there is no part with the tag "${propulsion.attachedTo}"`);
  }
  return {
    type: 'airplane',
    name,
    parts,
    surfaces,
    fuselageDragArea: readNumber(root, 'fuselageDragAreaM2', '', problems, { min: 0 }),
    propulsion,
  };
}

// Checks an already parsed JSON value and turns it into a Drone.
export function parseDrone(source: unknown): Drone {
  const problems: string[] = [];
  if (!isObject(source)) throw new DroneFileError(['the file must contain a JSON object']);

  if (source.formatVersion !== DRONE_FORMAT_VERSION) {
    problems.push(`formatVersion: must be ${DRONE_FORMAT_VERSION}`);
  }
  const name = readString(source, 'name', '', problems);
  const parts = readParts(source, problems);

  let drone: Drone | undefined;
  if (source.type === 'quad') {
    drone = readQuad(source, name, parts, problems);
  } else if (source.type === 'airplane') {
    drone = readAirplane(source, name, parts, problems);
  } else {
    problems.push('type: must be "quad" or "airplane"');
  }

  if (problems.length > 0 || !drone) throw new DroneFileError(problems);
  return drone;
}

// Same, from the text of the file.
export function parseDroneText(text: string): Drone {
  let source: unknown;
  try {
    source = JSON.parse(text);
  } catch (error) {
    const reason = error instanceof Error ? error.message : String(error);
    throw new DroneFileError([`the file is not valid JSON: ${reason}`]);
  }
  return parseDrone(source);
}

// ------------------------------------------------------------------- writing

// 9 significant digits: removes the floating point noise (0.1 + 0.2).
const round = (value: number): number => Number(value.toPrecision(9));
const vectorToList = (v: Vector3): number[] => [round(v.x), round(v.y), round(v.z)];

function partToJson(part: Part): Json {
  const json: Json = { name: part.name };
  if (part.tag !== undefined) json.tag = part.tag;
  json.mass = { kg: round(part.mass) }; // always saved in kg
  json.positionM = vectorToList(part.position);
  json.sizeM = vectorToList(part.size);
  return json;
}

function surfaceToJson(surface: SurfaceSpec): Json {
  const json: Json = {
    name: surface.name,
    orientation: surface.orientation,
    positionM: vectorToList(surface.position),
    areaM2: round(surface.area),
    spanM: round(surface.span),
    aspectRatio: round(surface.aspectRatio),
    incidenceDeg: round(surface.incidenceDeg),
  };
  if (surface.orientation === 'horizontal') json.dihedralDeg = round(surface.dihedralDeg);
  if (surface.attachedTo !== undefined) json.attachedTo = surface.attachedTo;
  if (surface.control) {
    json.control = { channel: surface.control.channel, effectDeg: round(surface.control.effectDeg) };
  }
  return json;
}

export function droneToObject(drone: Drone): Json {
  const head = { formatVersion: DRONE_FORMAT_VERSION, type: drone.type, name: drone.name };
  const parts = drone.parts.map(partToJson);
  if (drone.type === 'quad') {
    return {
      ...head,
      parts,
      motors: { thrustCoeff: drone.thrustCoeff, torqueCoeff: drone.torqueCoeff },
      airDrag: { linear: drone.linearDrag, quadratic: drone.quadraticDrag },
    };
  }
  return {
    ...head,
    parts,
    surfaces: drone.surfaces.map(surfaceToJson),
    fuselageDragAreaM2: round(drone.fuselageDragArea),
    propulsion: {
      positionM: vectorToList(drone.propulsion.position),
      staticThrustN: round(drone.propulsion.staticThrust),
      zeroThrustSpeedMs: round(drone.propulsion.zeroThrustSpeed),
      ...(drone.propulsion.attachedTo !== undefined ? { attachedTo: drone.propulsion.attachedTo } : {}),
    },
  };
}

// Very small numbers are easier to read as 1.5e-6 than as 0.0000015.
function formatNumber(value: number): string {
  return value !== 0 && Math.abs(value) < 1e-3 ? value.toExponential(8).replace(/\.?0+e/, 'e') : JSON.stringify(value);
}

function formatPrimitive(value: unknown): string {
  return typeof value === 'number' ? formatNumber(value) : JSON.stringify(value);
}

// JSON text where short things stay on one line: [x, y, z] and { "kg": 0.11 }.
function format(value: unknown, indent: string): string {
  if (Array.isArray(value)) {
    if (value.every((item) => typeof item === 'number')) return `[${value.map(formatNumber).join(', ')}]`;
    const inner = `${indent}  `;
    return `[\n${value.map((item) => inner + format(item, inner)).join(',\n')}\n${indent}]`;
  }
  if (isObject(value)) {
    const entries = Object.entries(value);
    const flat = entries.every(([, item]) => item === null || typeof item !== 'object');
    if (flat) return `{ ${entries.map(([key, item]) => `${JSON.stringify(key)}: ${formatPrimitive(item)}`).join(', ')} }`;
    const inner = `${indent}  `;
    const lines = entries.map(([key, item]) => `${inner}${JSON.stringify(key)}: ${format(item, inner)}`);
    return `{\n${lines.join(',\n')}\n${indent}}`;
  }
  return formatPrimitive(value);
}

export function droneToJson(drone: Drone): string {
  return `${format(droneToObject(drone), '')}\n`;
}

// The problems of a drone that is already in memory (for example after an edit).
// Empty list = valid. It uses the same checks as reading a file.
export function droneProblems(drone: Drone): string[] {
  try {
    parseDrone(droneToObject(drone));
    return [];
  } catch (error) {
    if (error instanceof DroneFileError) return error.problems;
    throw error;
  }
}
