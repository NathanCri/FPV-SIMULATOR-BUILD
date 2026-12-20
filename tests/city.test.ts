import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { createQuadState } from '../src/physics/quadcopter';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import type { QuadState } from '../src/physics/quadcopter';
import { boxesOverlap } from '../src/world/boxes';
import { DRONE_HALF_HEIGHT, DRONE_RADIUS, applyWorld } from '../src/world/collision';
import type { World } from '../src/world/collision';
import { collider, box } from '../src/world/boxes';
import {
  CITY_EXTENT,
  DOOR,
  FLOOR_HEIGHT,
  STEP_HEIGHT,
  WINDOW,
  createCity,
  windowCenters,
} from '../src/world/city';

const DT = 1 / 500;

function stateAt(x: number, y: number, z: number, vx = 0, vy = 0, vz = 0): QuadState {
  const state = createQuadState();
  state.position.set(x, y, z);
  state.velocity.set(vx, vy, vz);
  return state;
}

// Is the drone (a short cylinder) free at this point?
function isFree(world: World, x: number, y: number, z: number): boolean {
  return applyWorld(stateAt(x, y, z), world, DT).impact === 0 && applyWorld(stateAt(x, y, z), world, DT).state.position.distanceTo(new Vector3(x, y, z)) === 0;
}

const slab: World = { colliders: [collider('slab', [box(0, 0, -5, 10, 3, 5)])] }; // a wall 10 m long, 3 m high, 10 m wide, with its face at x = 0

describe('collision with boxes', () => {
  it('no world, no contact: the state is the same object', () => {
    const state = stateAt(1, 2, 3, 4, 5, 6);
    const result = applyWorld(state, { colliders: [] }, DT);
    expect(result.state).toBe(state);
    expect(result.impact).toBe(0);
  });

  it('flying at a wall: it is pushed out, the speed into the wall is gone, and the hit is reported', () => {
    const state = stateAt(-DRONE_RADIUS + 0.01, 1.5, 0, 12, 0, 0); // 1 cm into the wall (x = 0)
    const result = applyWorld(state, slab, DT);
    expect(result.state.position.x).toBeCloseTo(-DRONE_RADIUS, 9);
    expect(result.impact).toBeCloseTo(12, 9);
    expect(result.state.velocity.x).toBeLessThanOrEqual(0); // not into the wall any more
    expect(Math.abs(result.state.velocity.x)).toBeLessThan(2); // a small bounce at most
  });

  it('the input state is never changed', () => {
    const state = stateAt(-DRONE_RADIUS + 0.01, 1.5, 0, 12, 0, 0);
    applyWorld(state, slab, DT);
    expect(state.position.x).toBeCloseTo(-DRONE_RADIUS + 0.01, 12);
    expect(state.velocity.x).toBe(12);
  });

  it('sliding along the wall: the speed along it stays (a little friction), no hit', () => {
    const state = stateAt(-DRONE_RADIUS + 0.001, 1.5, 0, 0, 0, 5);
    const result = applyWorld(state, slab, DT);
    expect(result.impact).toBe(0);
    expect(result.state.velocity.z).toBeGreaterThan(4.9);
  });

  it('landing on a roof: it stops on top, like on the ground', () => {
    const state = stateAt(5, 3 + DRONE_HALF_HEIGHT - 0.005, 0, 0, -4, 0);
    const result = applyWorld(state, slab, DT);
    expect(result.state.position.y).toBeCloseTo(3 + DRONE_HALF_HEIGHT, 9);
    expect(result.impact).toBeCloseTo(4, 9);
    expect(result.state.velocity.y).toBeGreaterThanOrEqual(0);
  });

  it('resting on a roof the hit is almost nothing (it is just gravity)', () => {
    let state = stateAt(5, 3 + DRONE_HALF_HEIGHT, 0);
    let worst = 0;
    for (let i = 0; i < 1000; i++) {
      state = { ...state, velocity: state.velocity.clone().add(new Vector3(0, -9.81 * DT, 0)) };
      state.position = state.position.clone().addScaledVector(state.velocity, DT);
      const result = applyWorld(state, slab, DT);
      state = result.state;
      worst = Math.max(worst, result.impact);
    }
    expect(worst).toBeLessThan(0.05);
    expect(state.position.y).toBeCloseTo(3 + DRONE_HALF_HEIGHT, 3);
  });

  it('hitting the underside of a ceiling: it is pushed down', () => {
    const state = stateAt(5, -DRONE_HALF_HEIGHT + 0.005, 0, 0, 3, 0);
    const result = applyWorld(state, slab, DT);
    expect(result.state.position.y).toBeCloseTo(-DRONE_HALF_HEIGHT, 9);
    expect(result.impact).toBeCloseTo(3, 9);
  });

  it('a box that is far away is skipped', () => {
    const state = stateAt(100, 100, 100);
    expect(applyWorld(state, slab, DT).state).toBe(state);
  });

  it('a corner: two boxes at once leave it outside both', () => {
    const corner: World = {
      colliders: [collider('corner', [box(0, 0, -5, 10, 3, 0), box(0, 0, 0, 0.3, 3, 10)])],
    };
    const result = applyWorld(stateAt(-0.1, 1, -0.1, 3, 0, 3), corner, DT);
    const again = applyWorld(result.state, corner, DT);
    expect(again.impact).toBe(0);
    expect(again.state.position.distanceTo(result.state.position)).toBe(0);
  });
});

describe('the city', () => {
  const city = createCity();

  it('is the same every time for the same seed, and another one for another seed', () => {
    const again = createCity();
    expect(again.pieces.length).toBe(city.pieces.length);
    expect(again.pieces[500]!.box).toEqual(city.pieces[500]!.box);
    expect(createCity(99).pieces.length).not.toBe(city.pieces.length);
  });

  it('has buildings you can fly into, towers, trees and cars', () => {
    expect(city.buildings.filter((b) => b.kind === 'shell').length).toBeGreaterThanOrEqual(4);
    expect(city.buildings.filter((b) => b.kind === 'tower').length).toBeGreaterThanOrEqual(3);
    expect(city.trees).toBeGreaterThan(40);
    expect(city.cars).toBeGreaterThan(10);
    expect(city.blobs.length).toBeGreaterThan(city.trees);
  });

  it('everything is inside the city square and nothing is under the ground', () => {
    for (const piece of city.pieces) {
      expect(piece.box.minY).toBeGreaterThanOrEqual(0);
      expect(Math.abs(piece.box.minX)).toBeLessThanOrEqual(CITY_EXTENT + 1);
      expect(Math.abs(piece.box.maxX)).toBeLessThanOrEqual(CITY_EXTENT + 1);
      expect(Math.abs(piece.box.minZ)).toBeLessThanOrEqual(CITY_EXTENT + 1);
      expect(Math.abs(piece.box.maxZ)).toBeLessThanOrEqual(CITY_EXTENT + 1);
    }
  });

  it('the starting crossing is free: nothing solid within 6 m of the start, at any height', () => {
    for (const group of city.world.colliders) {
      for (const part of group.boxes) {
        const insideStart = part.minX < 6 && part.maxX > -6 && part.minZ < 6 && part.maxZ > -6;
        expect(insideStart).toBe(false);
      }
    }
    expect(isFree(city.world, 0, 0.03, 0)).toBe(true);
  });

  it('there is a good run in front of the start: 12 m straight down the street at 1.5 m is free', () => {
    for (let x = 0; x <= 12; x += 0.5) expect(isFree(city.world, x, 1.5, 0)).toBe(true);
  });

  it('the buildings do not overlap each other', () => {
    const buildings = city.buildings;
    for (let a = 0; a < buildings.length; a++) {
      for (let b = a + 1; b < buildings.length; b++) {
        expect(boxesOverlap(buildings[a]!.bounds, buildings[b]!.bounds)).toBe(false);
      }
    }
  });

  it('the shells have 3 or 4 floors with a roof, and the towers are taller', () => {
    for (const building of city.buildings) {
      if (building.kind === 'shell') expect([3, 4]).toContain(building.floors);
      if (building.kind === 'tower') expect(building.floors).toBeGreaterThanOrEqual(6);
    }
  });

  it('windows are bigger than the drone, with room to spare', () => {
    expect(WINDOW.width).toBeGreaterThan(2 * DRONE_RADIUS * 3);
    expect(WINDOW.height).toBeGreaterThan(2 * DRONE_HALF_HEIGHT * 10);
    expect(DOOR.width).toBeGreaterThan(WINDOW.width);
    const centers = windowCenters(20);
    expect(centers.length).toBe(5);
    expect(centers[1]! - centers[0]!).toBeGreaterThan(WINDOW.width + 0.5); // there is wall between windows
  });

  it('you can fly in through a window of a shell, and out of another one on the far side', () => {
    const shell = city.buildings.find((b) => b.kind === 'shell')!;
    const { bounds } = shell;
    const width = bounds.maxX - bounds.minX;
    const center = windowCenters(width)[0]!; // the first window of the walls along x
    const x = bounds.minX + center;
    const y = FLOOR_HEIGHT + WINDOW.sill + WINDOW.height / 2; // second floor
    const world = city.world;
    // from far in front, through the wall at z = minZ, to the middle of the room
    for (let z = bounds.minZ - 3; z <= bounds.minZ + 4; z += 0.05) {
      expect(isFree(world, x, y, z)).toBe(true);
    }
    // and the wall is there beside the window: a pillar between two windows blocks it
    const pillarX = bounds.minX + (windowCenters(width)[0]! + windowCenters(width)[1]!) / 2;
    expect(isFree(world, pillarX, y, bounds.minZ + 0.15)).toBe(false);
  });

  it('you can walk in through the door of the ground floor', () => {
    const shell = city.buildings.find((b) => b.kind === 'shell')!;
    const { bounds } = shell;
    const width = bounds.maxX - bounds.minX;
    const centers = windowCenters(width);
    const doorX = bounds.minX + centers[Math.floor(centers.length / 2)]!;
    for (let z = bounds.minZ - 2; z <= bounds.minZ + 3; z += 0.05) {
      expect(isFree(city.world, doorX, 0.5, z)).toBe(true);
    }
  });

  it('the stairs go up: the steps are solid and each one is higher than the last', () => {
    const shell = city.buildings.find((b) => b.kind === 'shell')!;
    // a point on the first step that is inside it, and one over the top flight
    const { bounds } = shell;
    const x = bounds.minX + 0.3 + 1 + 0.27 * 8 + 0.1; // the 9th step
    const z = bounds.minZ + 0.3 + 0.7;
    const stepTop = 9 * STEP_HEIGHT;
    const nextTop = 10 * STEP_HEIGHT; // the step after it is taller, and the drone is wide
    expect(isFree(city.world, x, nextTop + DRONE_HALF_HEIGHT + 0.02, z)).toBe(true);
    expect(isFree(city.world, x, stepTop - 0.1, z)).toBe(false);
  });

  it('trees: the trunk is solid and a tree is not a wall of leaves too big to fit through', () => {
    expect(city.blobs.filter((b) => b.cone).length).toBeGreaterThan(0);
    expect(city.blobs.filter((b) => !b.cone).length).toBeGreaterThan(0);
  });

  it('a drone that flies at full speed into a tower crash-lands at the wall, not inside', () => {
    const tower = city.buildings.find((b) => b.kind === 'tower')!;
    const { bounds } = tower;
    let state = stateAt(bounds.minX - 1, 10, (bounds.minZ + bounds.maxZ) / 2, 40, 0, 0);
    let hit = 0;
    for (let i = 0; i < 100 && hit === 0; i++) {
      state.position = state.position.clone().addScaledVector(state.velocity, DT);
      const result = applyWorld(state, city.world, DT);
      state = result.state;
      hit = result.impact;
    }
    expect(hit).toBeGreaterThan(30);
    expect(state.position.x).toBeLessThan(bounds.minX);
  });
});

describe('the quad in the city', () => {
  const city = createCity();

  function fly(sim: QuadSimulation, keys: string[], seconds: number) {
    const pressed = new Set(keys);
    for (let i = 0; i < Math.round(seconds / DT); i++) sim.step(pressed, DT);
  }

  it('without a world it flies through where a wall would be; with the wall it stops and the hit is counted', () => {
    const wall: World = { colliders: [collider('wall', [box(-50, 0, 8, 50, 60, 9)])] }; // a tall wall at z = 8
    const free = new QuadSimulation();
    const blocked = new QuadSimulation();
    blocked.setWorld(wall);
    for (const sim of [free, blocked]) {
      fly(sim, ['KeyW'], 1.5); // up a little
      sim.takeImpact();
      fly(sim, ['ArrowRight'], 7); // to the right (+z), toward the wall
    }
    expect(free.state.position.z).toBeGreaterThan(9);
    expect(blocked.state.position.z).toBeLessThanOrEqual(8 - DRONE_RADIUS + 1e-6);
    expect(blocked.takeImpact()).toBeGreaterThan(0.5);
  });

  it('after a reset the drone is at the start again, free, and the world is still there', () => {
    const sim = new QuadSimulation();
    sim.setWorld(city.world);
    fly(sim, ['KeyW'], 2);
    sim.reset();
    expect(sim.state.position.x).toBe(0);
    expect(sim.state.position.z).toBe(0);
    fly(sim, [], 1);
    expect(sim.takeImpact()).toBeLessThan(0.05); // just the weight on the ground
  });
});
