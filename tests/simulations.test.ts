import { describe, it, expect } from 'vitest';
import { PHYSICS_DT } from '../src/physics/constants';
import { flightData } from '../src/telemetry/flightData';
import { AirplaneSimulation } from '../src/simulations/airplaneSimulation';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import type { Simulation } from '../src/simulations/types';

function run(sim: Simulation, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) sim.step(pressed, PHYSICS_DT);
}

describe('flight data with a ground offset', () => {
  it('altitude is measured from the ground of each vehicle', () => {
    const airplane = new AirplaneSimulation();
    const data = flightData(airplane.state, airplane.motorSpeeds, airplane.maxMotorSpeed, airplane.groundOffset);
    expect(data.altitude).toBeCloseTo(0, 9);
  });
});

describe('quad simulation', () => {
  it('starts on the ground, takes off with [W] and flies', () => {
    const quad = new QuadSimulation();
    expect(quad.state.position.y).toBeGreaterThan(0);
    run(quad, ['KeyW'], 1.5);
    expect(quad.state.position.y).toBeGreaterThan(0.5);
  });

  it('reset() puts it back on the ground, stopped', () => {
    const quad = new QuadSimulation();
    run(quad, ['KeyW'], 1.5);
    quad.reset();
    expect(quad.state.velocity.length()).toBe(0);
    expect(quad.state.position.y).toBeLessThan(0.1);
  });

  it('updateModel() moves the 3D model to the position of the physics', () => {
    const quad = new QuadSimulation();
    run(quad, ['KeyW'], 1.5);
    quad.updateModel(1 / 60);
    expect(quad.model.position.y).toBeCloseTo(quad.state.position.y, 9);
  });
});

describe('airplane simulation', () => {
  it('starts on the runway, stopped, at zero altitude', () => {
    const plane = new AirplaneSimulation();
    expect(plane.state.velocity.length()).toBe(0);
    expect(plane.hasRunway).toBe(true);
    expect(plane.infoLines().join(' ')).toContain('on the ground');
  });

  it('does not move without throttle', () => {
    const plane = new AirplaneSimulation();
    run(plane, [], 3);
    expect(plane.state.position.x).toBeCloseTo(0, 6);
  });

  it('takes off: throttle for 3 s, then pull back', () => {
    const plane = new AirplaneSimulation();
    run(plane, ['KeyW'], 3); // throttle goes to 100% in 2.5 s
    run(plane, ['ArrowDown'], 1.5);
    run(plane, [], 3);
    expect(plane.state.position.y).toBeGreaterThan(2);
    expect(plane.infoLines().join(' ')).toContain('flying');
  });

  it('[F] starts it flying level at 25 m and it keeps the altitude', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    expect(plane.state.position.y).toBeCloseTo(25, 6);
    run(plane, [], 8);
    expect(plane.state.position.y).toBeGreaterThan(24.8);
    expect(plane.state.position.y).toBeLessThan(25.2);
  });

  it('crashes when it dives into the ground, and stays crashed until reset', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    run(plane, ['KeyX', 'ArrowUp'], 12); // throttle 0 and the nose pushed down
    expect(plane.infoLines().join(' ')).toContain('CRASHED');
    expect(plane.state.velocity.length()).toBe(0);
    plane.reset();
    expect(plane.infoLines().join(' ')).toContain('on the ground');
  });

  it('updateModel() moves the 3D model to the position of the physics', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    run(plane, [], 1);
    plane.updateModel(1 / 60);
    expect(plane.model.position.x).toBeCloseTo(plane.state.position.x, 9);
    expect(plane.model.position.y).toBeCloseTo(plane.state.position.y, 9);
  });

  it('shows a STALL warning when the angle of attack is too high', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    // Power off, nose up and hold: it slows down and the angle of attack grows
    let warned = false;
    const pressed = new Set(['KeyX', 'ArrowDown']);
    for (let i = 0; i < 6 * 500; i++) {
      plane.step(pressed, PHYSICS_DT);
      if (i % 25 === 0 && plane.infoLines().join(' ').includes('STALL')) warned = true;
    }
    expect(warned).toBe(true);
  });
});
