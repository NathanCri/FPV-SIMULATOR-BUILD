import { afterEach, beforeEach, describe, expect, it } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { loadRacingQuad } from '../src/drones/library';
import { quadParamsFromDrone } from '../src/parts/build';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import { createCity } from '../src/world/city';

const NO_KEYS: ReadonlySet<string> = new Set();
const upOf = (sim: QuadSimulation) => new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation).y;
function run(sim: QuadSimulation, seconds: number) {
  for (let i = 0; i < seconds / PHYSICS_DT; i++) sim.step(NO_KEYS, PHYSICS_DT);
}

describe('crashes', () => {
  beforeEach(() => {
    QuadSimulation.radioControlsByDefault = true;
    QuadSimulation.armingRequired = true;
  });
  afterEach(() => {
    QuadSimulation.radioControlsByDefault = false;
    QuadSimulation.armingRequired = false;
  });

  it('a hard hit on a building turns the drone, stops the motors and it falls', () => {
    const sim = new QuadSimulation();
    sim.setWorld(createCity().world);
    sim.handleKey('Space');
    sim.startHovering(5);
    sim.state.velocity.set(30 * Math.cos(1), 0, 30 * Math.sin(1));
    let spin = 0;
    for (let i = 0; i < 4 / PHYSICS_DT; i++) {
      sim.step(NO_KEYS, PHYSICS_DT);
      spin = Math.max(spin, sim.state.omega.length());
    }
    expect(sim.armed).toBe(false);
    expect(spin).toBeGreaterThan(3);
    expect(sim.state.position.y).toBeLessThan(1);
  });

  it.each([30, 60, 80, 120, 160])('dropped with the motors off at %i degrees, it ends up flat', (degrees) => {
    const sim = new QuadSimulation();
    sim.state.position.y = 3;
    sim.state.orientation.copy(new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), (degrees * Math.PI) / 180));
    run(sim, 5);
    expect(Math.abs(upOf(sim))).toBeGreaterThan(0.98);
    expect(sim.state.omega.length()).toBeLessThan(0.5);
  });

  it('more parts in the air make more drag', () => {
    const drone = loadRacingQuad();
    const before = quadParamsFromDrone(drone).quadraticDrag!;
    drone.parts.push({ name: 'box', mass: 0.05, position: new Vector3(), size: new Vector3(0.1, 0.05, 0.1) });
    expect(quadParamsFromDrone(drone).quadraticDrag!).toBeGreaterThan(before * 1.2);
  });
});