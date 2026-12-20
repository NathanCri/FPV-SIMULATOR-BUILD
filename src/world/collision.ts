import { Vector3 } from 'three';
import type { QuadState } from '../physics/quadcopter';
import type { Box, Collider } from './boxes';

// The drone as a short upright cylinder (a disk): wide enough for the propellers, as
// thin as the landing gear. Against a box with axes that is the box grown by the radius
// (sides) and by the half height (top and bottom), and the drone is a single point.
export const DRONE_RADIUS = 0.18; // m, from the center to the tip of a propeller (and a bit more)
export const DRONE_HALF_HEIGHT = 0.03; // m, the same as GROUND_CLEARANCE: it rests on a roof like on the ground
const BOUNCE = 0.1; // fraction of the speed that comes back from a wall
const SLIDE_TIME = 0.15; // s, how fast the speed along a surface dies while touching it (like the ground)

export interface World {
  colliders: readonly Collider[];
}

export const EMPTY_WORLD: World = { colliders: [] };

export interface WorldContact {
  state: QuadState;
  impact: number; // m/s, the speed against the surface of the hardest hit in this step (0 = none)
}

// Push the drone out of every box it is inside of and take away the speed into it.
// The steps of the physics are small (a drone at 40 m/s moves 8 cm per step), much less than
// the thickness of a wall, so the way out is the one with the least depth.
export function applyWorld(state: QuadState, world: World, dt: number): WorldContact {
  const p = state.position;
  const grown = Math.max(DRONE_RADIUS, DRONE_HALF_HEIGHT);
  let position: Vector3 | undefined;
  let velocity: Vector3 | undefined;
  let impact = 0;

  for (const group of world.colliders) {
    const b = group.bounds;
    const at = position ?? p;
    if (
      at.x < b.minX - grown || at.x > b.maxX + grown ||
      at.y < b.minY - grown || at.y > b.maxY + grown ||
      at.z < b.minZ - grown || at.z > b.maxZ + grown
    ) {
      continue;
    }
    for (const part of group.boxes) {
      const now = position ?? p;
      const depths = penetration(part, now);
      if (!depths) continue;
      position ??= p.clone();
      velocity ??= state.velocity.clone();
      impact = Math.max(impact, pushOut(position, velocity, depths, dt));
    }
  }

  if (!position || !velocity) return { state, impact: 0 };
  return { state: { ...state, position, velocity }, impact };
}

// How far the point is inside the grown box, going out through each of the 6 faces.
// undefined when it is not inside.
interface Depths {
  toMinX: number;
  toMaxX: number;
  toMinY: number;
  toMaxY: number;
  toMinZ: number;
  toMaxZ: number;
}

function penetration(b: Box, p: Vector3): Depths | undefined {
  const r = DRONE_RADIUS;
  const h = DRONE_HALF_HEIGHT;
  if (p.x <= b.minX - r || p.x >= b.maxX + r) return undefined;
  if (p.y <= b.minY - h || p.y >= b.maxY + h) return undefined;
  if (p.z <= b.minZ - r || p.z >= b.maxZ + r) return undefined;
  return {
    toMinX: p.x - (b.minX - r),
    toMaxX: b.maxX + r - p.x,
    toMinY: p.y - (b.minY - h),
    toMaxY: b.maxY + h - p.y,
    toMinZ: p.z - (b.minZ - r),
    toMaxZ: b.maxZ + r - p.z,
  };
}

// Moves the point out through the closest face; returns the speed that hit that face.
function pushOut(position: Vector3, velocity: Vector3, d: Depths, dt: number): number {
  const options: [number, 'x' | 'y' | 'z', 1 | -1][] = [
    [d.toMinX, 'x', -1],
    [d.toMaxX, 'x', 1],
    [d.toMinY, 'y', -1],
    [d.toMaxY, 'y', 1],
    [d.toMinZ, 'z', -1],
    [d.toMaxZ, 'z', 1],
  ];
  let best = options[0]!;
  for (const option of options) if (option[0] < best[0]) best = option;
  const [depth, axis, side] = best;

  position[axis] += side * depth;
  // The speed toward the surface (the surface faces `side`, so into it is -side)
  const into = -side * velocity[axis];
  if (into > 0) {
    velocity[axis] = side * into * BOUNCE;
  }
  // Rubbing on the surface slows the drone down (the same friction as the ground)
  const friction = Math.exp(-dt / SLIDE_TIME);
  for (const other of ['x', 'y', 'z'] as const) {
    if (other !== axis) velocity[other] *= friction;
  }
  return Math.max(into, 0);
}
