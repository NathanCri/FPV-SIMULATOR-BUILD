import { box, boxAt, collider } from './boxes';
import type { Box, Collider } from './boxes';
import type { World } from './collision';

// A small CITY to fly through: streets with cars and lamps, blocks with towers, buildings you can
// fly into (windows, doors, floors, stairs), parks with trees and bushes.
//
// It is made of boxes. Everything is a pure function of the seed: the same seed gives the same
// city, so the tests (and the pilot) can count on where things are.
//
// Plan (top view, +x to the right, +z down; the drone starts in the middle of the crossing at 0, 0
// looking along +x, down a street):
//   streets are 12 m wide, every 40 m, along x and along z; the blocks are 28 m wide in between;
//   a sidewalk of 2 m runs around each block, so there are 24 x 24 m for the buildings.

export const STREET_PERIOD = 40; // m, from the middle of one street to the middle of the next
export const STREET_WIDTH = 12; // m
export const BLOCK_SIZE = STREET_PERIOD - STREET_WIDTH; // m
const SIDEWALK = 2; // m
export const LOT_SIZE = BLOCK_SIZE - 2 * SIDEWALK; // m, where the buildings stand
export const BLOCKS_EACH_WAY = [-3, -2, -1, 0, 1, 2] as const; // block k is centered at k * 40 + 20
export const CITY_EXTENT = 126; // m, from the middle to the edge (the city is a square; the outer streets are on the edge)
export const FLOOR_HEIGHT = 3.2; // m
export const WINDOW = { width: 1.8, height: 1.6, sill: 0.9, spacing: 3.2 } as const;
export const DOOR = { width: 2.4, height: 2.5 } as const;
export const START_CLEAR = 14; // m around the starting point where there are no cars (the lamps are farther)
const WALL = 0.3; // m, thickness of the walls
const SLAB = 0.25; // m, thickness of a floor
export const STEP_HEIGHT = 0.2; // m
const STEP_TREAD = 0.27; // m

// A thing to draw: a box and its color. `solid` = the drone hits it.
export interface Piece {
  box: Box;
  color: number;
  solid: boolean;
}

// A round thing to draw (crowns of trees and bushes): the drone hits the box in `hit`
export interface Blob {
  x: number;
  y: number; // center
  z: number;
  radius: number;
  height: number; // total height of the blob (a cone is tall, a bush is flat)
  color: number;
  cone: boolean;
}

export interface BuildingInfo {
  name: string;
  kind: 'shell' | 'tower' | 'lot';
  bounds: Box;
  floors: number;
}

export interface City {
  seed: number;
  world: World;
  pieces: Piece[]; // all the boxes, solid or not (windows, roads, grass...)
  blobs: Blob[];
  buildings: BuildingInfo[];
  trees: number;
  cars: number;
}

// ---------------------------------------------------------------- random numbers

// mulberry32: small, fast and repeatable (Math.random could not be tested)
function createRandom(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const BUILDING_COLORS = [0xc9b79c, 0x9c5a46, 0x8d949c, 0x6f8196, 0xe0d8c3, 0x7d6b5a, 0xb08968, 0x5f6b75];
const CAR_COLORS = [0xc0392b, 0x2e86c1, 0xf4d03f, 0xecf0f1, 0x2c3e50, 0x27ae60, 0xe67e22, 0x7f8c8d];
const LEAF_COLORS = [0x3f7d3a, 0x4c8c3f, 0x2f6b3a, 0x5a9a42, 0x3a7048];
const WINDOW_COLOR = 0x1c2b3c;

// ---------------------------------------------------------------- the builder

class Builder {
  pieces: Piece[] = [];
  blobs: Blob[] = [];
  colliders: Collider[] = [];
  buildings: BuildingInfo[] = [];
  trees = 0;
  cars = 0;
  readonly random: () => number;

  constructor(seed: number) {
    this.random = createRandom(seed);
  }

  pick<T>(list: readonly T[]): T {
    return list[Math.floor(this.random() * list.length)]!;
  }

  range(min: number, max: number): number {
    return min + this.random() * (max - min);
  }

  // Something to draw only
  decor(b: Box, color: number) {
    this.pieces.push({ box: b, color, solid: false });
  }

  // A group of solid boxes
  solid(name: string, boxes: Box[], color: number) {
    for (const b of boxes) this.pieces.push({ box: b, color, solid: true });
    this.colliders.push(collider(name, boxes));
  }
}

// ---------------------------------------------------------------- walls with holes

interface Opening {
  from: number; // m along the wall
  to: number;
  bottom: number; // m above the floor
  top: number;
}

// One wall of one floor as boxes: pillars between the openings, and a strip under and over each opening.
// axis 'x': the wall runs along x at z = fixed (thickness in z); axis 'z': the other way.
function wallOfFloor(
  axis: 'x' | 'z',
  start: number,
  length: number,
  fixed: number,
  floorBottom: number,
  openings: readonly Opening[],
): Box[] {
  const boxes: Box[] = [];
  const add = (u0: number, u1: number, v0: number, v1: number) => {
    if (u1 - u0 < 1e-6 || v1 - v0 < 1e-6) return;
    const y0 = floorBottom + v0;
    const y1 = floorBottom + v1;
    if (axis === 'x') boxes.push(box(start + u0, y0, fixed - WALL / 2, start + u1, y1, fixed + WALL / 2));
    else boxes.push(box(fixed - WALL / 2, y0, start + u0, fixed + WALL / 2, y1, start + u1));
  };
  let cursor = 0;
  for (const hole of [...openings].sort((a, b) => a.from - b.from)) {
    add(cursor, hole.from, 0, FLOOR_HEIGHT); // pillar
    add(hole.from, hole.to, 0, hole.bottom); // under
    add(hole.from, hole.to, hole.top, FLOOR_HEIGHT); // over
    cursor = hole.to;
  }
  add(cursor, length, 0, FLOOR_HEIGHT);
  return boxes;
}

// How many windows fit in a wall and where they are (centers along the wall)
export function windowCenters(length: number): number[] {
  const count = Math.max(1, Math.floor((length - 1) / WINDOW.spacing));
  const gap = length / count;
  return Array.from({ length: count }, (_, i) => gap * (i + 0.5));
}

function openingsFor(length: number, floor: number, withDoor: boolean): Opening[] {
  const centers = windowCenters(length);
  const doorIndex = Math.floor(centers.length / 2);
  return centers.map((center, i) => {
    if (floor === 0 && withDoor && i === doorIndex) {
      return { from: center - DOOR.width / 2, to: center + DOOR.width / 2, bottom: 0, top: DOOR.height };
    }
    return {
      from: center - WINDOW.width / 2,
      to: center + WINDOW.width / 2,
      bottom: WINDOW.sill,
      top: WINDOW.sill + WINDOW.height,
    };
  });
}

// ---------------------------------------------------------------- buildings

// A building you can fly into: 4 walls with windows and a door, floors, stairs, a roof.
function addShell(b: Builder, x0: number, z0: number, width: number, depth: number, floors: number, name: string) {
  const color = b.pick(BUILDING_COLORS);
  const x1 = x0 + width;
  const z1 = z0 + depth;
  const boxes: Box[] = [];

  for (let floor = 0; floor < floors; floor++) {
    const bottom = floor * FLOOR_HEIGHT;
    boxes.push(...wallOfFloor('x', x0, width, z0 + WALL / 2, bottom, openingsFor(width, floor, true)));
    boxes.push(...wallOfFloor('x', x0, width, z1 - WALL / 2, bottom, openingsFor(width, floor, true)));
    boxes.push(...wallOfFloor('z', z0, depth, x0 + WALL / 2, bottom, openingsFor(depth, floor, false)));
    boxes.push(...wallOfFloor('z', z0, depth, x1 - WALL / 2, bottom, openingsFor(depth, floor, false)));
  }

  // The inside: floors with a hole for the stairs, and the stairs
  const ix0 = x0 + WALL;
  const ix1 = x1 - WALL;
  const iz0 = z0 + WALL;
  const iz1 = z1 - WALL;
  const steps = Math.round(FLOOR_HEIGHT / STEP_HEIGHT);
  const run = steps * STEP_TREAD;
  const stairWidth = 1.5;
  const sx0 = ix0 + 1;
  const sz0 = iz0;
  for (let floor = 1; floor < floors; floor++) {
    const top = floor * FLOOR_HEIGHT;
    const y0 = top - SLAB;
    boxes.push(box(ix0, y0, iz0, sx0, top, iz1)); // left of the hole
    boxes.push(box(sx0 + run, y0, iz0, ix1, top, iz1)); // right of the hole
    boxes.push(box(sx0, y0, sz0 + stairWidth, sx0 + run, top, iz1)); // beside the hole
  }
  for (let floor = 0; floor < floors - 1; floor++) {
    const base = floor * FLOOR_HEIGHT;
    for (let k = 0; k < steps; k++) {
      boxes.push(box(sx0 + k * STEP_TREAD, base, sz0, sx0 + (k + 1) * STEP_TREAD, base + (k + 1) * STEP_HEIGHT, sz0 + stairWidth));
    }
  }

  // The roof, with a low wall around it
  const roof = floors * FLOOR_HEIGHT;
  boxes.push(box(x0, roof - SLAB, z0, x1, roof + 0.05, z1));
  const parapet = 0.8;
  boxes.push(box(x0, roof, z0, x1, roof + parapet, z0 + WALL));
  boxes.push(box(x0, roof, z1 - WALL, x1, roof + parapet, z1));
  boxes.push(box(x0, roof, z0 + WALL, x0 + WALL, roof + parapet, z1 - WALL));
  boxes.push(box(x1 - WALL, roof, z0 + WALL, x1, roof + parapet, z1 - WALL));

  b.solid(name, boxes, color);
  b.buildings.push({ name, kind: 'shell', bounds: box(x0, 0, z0, x1, roof + parapet, z1), floors });
}

// A tall solid building with windows that are only painted on (you cannot fly in)
function addTower(b: Builder, x0: number, z0: number, width: number, depth: number, floors: number, name: string, kind: 'tower' | 'lot' = 'tower') {
  const color = b.pick(BUILDING_COLORS);
  const height = floors * FLOOR_HEIGHT;
  const body = box(x0, 0, z0, x0 + width, height, z0 + depth);
  const boxes = [body];
  // rooftop machines
  const units = 1 + Math.floor(b.random() * 3);
  for (let i = 0; i < units; i++) {
    const sx = b.range(1.5, 3);
    const sz = b.range(1.5, 3);
    const ux = b.range(x0 + 1, x0 + width - 1 - sx);
    const uz = b.range(z0 + 1, z0 + depth - 1 - sz);
    boxes.push(box(ux, height, uz, ux + sx, height + b.range(0.8, 1.8), uz + sz));
  }
  b.solid(name, boxes, color);

  // windows painted on the four faces
  const skin = 0.03;
  for (let floor = 0; floor < floors; floor++) {
    const y0 = floor * FLOOR_HEIGHT + WINDOW.sill;
    const y1 = y0 + WINDOW.height;
    for (const c of windowCenters(width)) {
      const u0 = x0 + c - WINDOW.width / 2;
      const u1 = x0 + c + WINDOW.width / 2;
      b.decor(box(u0, y0, z0 - skin, u1, y1, z0), WINDOW_COLOR);
      b.decor(box(u0, y0, z0 + depth, u1, y1, z0 + depth + skin), WINDOW_COLOR);
    }
    for (const c of windowCenters(depth)) {
      const u0 = z0 + c - WINDOW.width / 2;
      const u1 = z0 + c + WINDOW.width / 2;
      b.decor(box(x0 - skin, y0, u0, x0, y1, u1), WINDOW_COLOR);
      b.decor(box(x0 + width, y0, u0, x0 + width + skin, y1, u1), WINDOW_COLOR);
    }
  }
  b.buildings.push({ name, kind, bounds: body, floors });
}

// ---------------------------------------------------------------- trees, bushes, cars, lamps

function addTree(b: Builder, x: number, z: number, name: string, maxRadius = 2.4) {
  const trunkHeight = b.range(1.8, 3.2);
  const radius = b.range(1.3, maxRadius);
  const cone = b.random() < 0.3;
  const crownHeight = cone ? radius * 3 : radius * 1.8;
  const trunk = boxAt(x, trunkHeight / 2, z, 0.35, trunkHeight, 0.35);
  const crownCenter = trunkHeight + crownHeight * 0.4;
  // The drone hits the middle of the crown, a bit less than what you see (the leaves are light)
  const hit = boxAt(x, crownCenter, z, radius * 1.3, crownHeight * 0.8, radius * 1.3);
  b.solid(name, [trunk, hit], 0x6b4a2b);
  // The solid crown box is not drawn: the round crown is. Take it out of the drawing:
  b.pieces.pop();
  b.blobs.push({ x, y: crownCenter, z, radius, height: crownHeight, color: b.pick(LEAF_COLORS), cone });
  b.trees++;
}

function addBush(b: Builder, x: number, z: number, name: string) {
  const radius = b.range(0.45, 0.9);
  const height = radius * 1.2;
  b.solid(name, [boxAt(x, height / 2, z, radius * 1.2, height, radius * 1.2)], 0x3f7d3a);
  b.pieces.pop(); // drawn as a round blob instead
  b.blobs.push({ x, y: height / 2, z, radius, height, color: b.pick(LEAF_COLORS), cone: false });
}

function addCar(b: Builder, x: number, z: number, alongX: boolean, name: string) {
  const color = b.pick(CAR_COLORS);
  const length = 4.2;
  const width = 1.8;
  const sx = alongX ? length : width;
  const sz = alongX ? width : length;
  const body = boxAt(x, 0.15 + 0.4, z, sx, 0.8, sz);
  const cabin = boxAt(x, 0.95 + 0.3, z, alongX ? 2.2 : 1.6, 0.6, alongX ? 1.6 : 2.2);
  b.solid(name, [body, cabin], color);
  b.pieces[b.pieces.length - 1]!.color = 0x2b3948; // the cabin is darker (glass)
  b.cars++;
}

function addLamp(b: Builder, x: number, z: number, name: string) {
  b.solid(name, [boxAt(x, 2.6, z, 0.14, 5.2, 0.14), boxAt(x, 5.25, z, 0.5, 0.12, 0.5)], 0x4a4f56);
}

// ---------------------------------------------------------------- blocks

type BlockKind = 'shell' | 'tower' | 'mixed' | 'park' | 'parking';

function chooseBlock(b: Builder, i: number, j: number): BlockKind {
  // The two blocks beside the starting street are fixed, so the pilot always starts with a building to enter
  // and a park to fly over
  if (i === 0 && j === -1) return 'shell'; // x 0..40, z -40..0: to the left of the starting street, seen from the start
  if (i === 0 && j === 0) return 'park';
  const r = b.random();
  if (r < 0.22) return 'shell';
  if (r < 0.42) return 'tower';
  if (r < 0.62) return 'mixed';
  if (r < 0.9) return 'park';
  return 'parking';
}

function addBlock(b: Builder, i: number, j: number) {
  const cx = i * STREET_PERIOD + STREET_PERIOD / 2;
  const cz = j * STREET_PERIOD + STREET_PERIOD / 2;
  const lx0 = cx - LOT_SIZE / 2;
  const lz0 = cz - LOT_SIZE / 2;
  const kind = chooseBlock(b, i, j);
  const name = `block ${i},${j}`;

  // the sidewalk (lighter than the street)
  b.decor(box(cx - BLOCK_SIZE / 2, 0.006, cz - BLOCK_SIZE / 2, cx + BLOCK_SIZE / 2, 0.01, cz + BLOCK_SIZE / 2), 0x9a9da3);

  if (kind === 'shell') {
    const width = b.range(16, LOT_SIZE);
    const depth = b.range(14, LOT_SIZE - 2);
    const floors = 3 + Math.floor(b.random() * 2);
    addShell(b, cx - width / 2, cz - depth / 2, width, depth, floors, `${name} shell`);
  } else if (kind === 'tower') {
    const width = b.range(14, LOT_SIZE);
    const depth = b.range(14, LOT_SIZE);
    const floors = 6 + Math.floor(b.random() * 8);
    addTower(b, cx - width / 2, cz - depth / 2, width, depth, floors, `${name} tower`);
  } else if (kind === 'mixed') {
    const lot = (LOT_SIZE - 3) / 2; // 3 m alley between the lots
    let n = 0;
    for (let a = 0; a < 2; a++) {
      for (let c = 0; c < 2; c++) {
        if (b.random() < 0.2) continue; // an empty lot
        const w = b.range(7, lot);
        const d = b.range(7, lot);
        const x = lx0 + a * (lot + 3) + b.range(0, lot - w);
        const z = lz0 + c * (lot + 3) + b.range(0, lot - d);
        addTower(b, x, z, w, d, 2 + Math.floor(b.random() * 4), `${name} lot ${n++}`, 'lot');
      }
    }
  } else if (kind === 'park') {
    b.decor(box(lx0, 0.01, lz0, lx0 + LOT_SIZE, 0.014, lz0 + LOT_SIZE), 0x4f8a3c);
    const count = 7 + Math.floor(b.random() * 6);
    const placed: [number, number][] = [];
    for (let k = 0; k < count * 4 && placed.length < count; k++) {
      const x = lx0 + b.range(2, LOT_SIZE - 2);
      const z = lz0 + b.range(2, LOT_SIZE - 2);
      if (placed.some(([px, pz]) => Math.hypot(px - x, pz - z) < 4.5)) continue;
      placed.push([x, z]);
      addTree(b, x, z, `${name} tree ${placed.length}`);
    }
    for (let k = 0; k < 10; k++) {
      const x = lx0 + b.range(1, LOT_SIZE - 1);
      const z = lz0 + b.range(1, LOT_SIZE - 1);
      if (placed.some(([px, pz]) => Math.hypot(px - x, pz - z) < 2.5)) continue;
      placed.push([x, z]);
      addBush(b, x, z, `${name} bush ${k}`);
    }
    // a hedge along one side and a few benches
    b.solid(`${name} hedge`, [box(lx0, 0, lz0, lx0 + LOT_SIZE, 0.9, lz0 + 0.7)], 0x376b34);
    for (let k = 0; k < 3; k++) {
      const x = lx0 + 4 + k * 8 + b.range(-1, 1);
      b.solid(`${name} bench ${k}`, [box(x, 0, lz0 + LOT_SIZE / 2 - 0.3, x + 1.6, 0.5, lz0 + LOT_SIZE / 2 + 0.3)], 0x7a5a3a);
    }
  } else {
    // parking lot: cars in rows
    b.decor(box(lx0, 0.01, lz0, lx0 + LOT_SIZE, 0.012, lz0 + LOT_SIZE), 0x55585e);
    for (let row = 0; row < 3; row++) {
      for (let col = 0; col < 6; col++) {
        if (b.random() < 0.3) continue;
        addCar(b, lx0 + 2.5 + col * 4, lz0 + 3 + row * 8, true, `${name} car ${row},${col}`);
      }
    }
  }

  // trees along the sidewalk, on the two sides that look at the streets near the middle of the city
  for (let k = 0; k < 4; k++) {
    if (kind === 'park') break;
    const t = lx0 + 3 + k * 6.5;
    if (b.random() < 0.7) addTree(b, t, lz0 - 1.2, `${name} street tree n${k}`, 1.5);
    if (b.random() < 0.7) addTree(b, t, lz0 + LOT_SIZE + 1.2, `${name} street tree s${k}`, 1.5);
  }
}

// ---------------------------------------------------------------- the city

export function createCity(seed = 7): City {
  const b = new Builder(seed);

  // The street: one big dark slab under everything, with a white dashed line in the middle of each street
  b.decor(box(-CITY_EXTENT, 0, -CITY_EXTENT, CITY_EXTENT, 0.006, CITY_EXTENT), 0x2f3239);
  for (let k = -3; k <= 3; k++) {
    const line = k * STREET_PERIOD;
    for (let u = -CITY_EXTENT + 2; u < CITY_EXTENT - 2; u += 6) {
      if (Math.abs(u - 0) < STREET_WIDTH / 2 + 1 && Math.abs(line) < STREET_WIDTH / 2) continue;
      b.decor(box(u, 0.006, line - 0.1, u + 3, 0.008, line + 0.1), 0xe8e4d0); // along x
      b.decor(box(line - 0.1, 0.006, u, line + 0.1, 0.008, u + 3), 0xe8e4d0); // along z
    }
  }

  for (const i of BLOCKS_EACH_WAY) for (const j of BLOCKS_EACH_WAY) addBlock(b, i, j);

  // Lamps and parked cars along the streets (not at the crossings, and not in the middle of the start)
  for (const k of [-3, -2, -1, 0, 1, 2, 3]) {
    const line = k * STREET_PERIOD;
    for (let u = -CITY_EXTENT + 10; u < CITY_EXTENT - 8; u += 20) {
      const nearCrossing = Math.abs(((u % STREET_PERIOD) + STREET_PERIOD) % STREET_PERIOD) < 8 || Math.abs(((u % STREET_PERIOD) + STREET_PERIOD) % STREET_PERIOD - STREET_PERIOD) < 8;
      if (nearCrossing) continue;
      addLamp(b, u, line - STREET_WIDTH / 2 + 0.6, `lamp x ${k},${u}`);
      addLamp(b, line + STREET_WIDTH / 2 - 0.6, u, `lamp z ${k},${u}`);
      // (the random numbers are drawn first, so the cars elsewhere do not change if this rule does)
      const carX = b.random() < 0.6;
      const carZ = b.random() < 0.6;
      const free = (x: number, z: number) => Math.hypot(x, z) > START_CLEAR;
      if (carX && free(u + 5, line + STREET_WIDTH / 2 - 1.6)) addCar(b, u + 5, line + STREET_WIDTH / 2 - 1.6, true, `car x ${k},${u}`);
      if (carZ && free(line - STREET_WIDTH / 2 + 1.6, u + 5)) addCar(b, line - STREET_WIDTH / 2 + 1.6, u + 5, false, `car z ${k},${u}`);
    }
  }

  return {
    seed,
    world: { colliders: b.colliders },
    pieces: b.pieces,
    blobs: b.blobs,
    buildings: b.buildings,
    trees: b.trees,
    cars: b.cars,
  };
}
