import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import { PHYSICS_DT } from '../src/physics/constants';
import { flightData } from '../src/telemetry/flightData';
import { AirplaneSimulation } from '../src/simulations/airplaneSimulation';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import type { Simulation } from '../src/simulations/types';

const DEG = Math.PI / 180;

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

  it('takes off: throttle for 3 s, then pull back (manual mode)', () => {
    const plane = new AirplaneSimulation();
    plane.assisted = false;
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

  it('crashes when it dives into the ground (manual mode), and stays crashed until reset', () => {
    const plane = new AirplaneSimulation();
    plane.assisted = false;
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

  it('shows a STALL warning when the angle of attack is too high (manual mode)', () => {
    const plane = new AirplaneSimulation();
    plane.assisted = false; // in the assisted mode the stall protection would stop this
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

  it('starts in the assisted mode, and [M] switches to manual and back', () => {
    const plane = new AirplaneSimulation();
    expect(plane.assisted).toBe(true);
    expect(plane.infoLines().join(' ')).toContain('assisted');
    plane.handleKey('KeyM');
    expect(plane.assisted).toBe(false);
    expect(plane.infoLines().join(' ')).toContain('manual');
    plane.handleKey('KeyM');
    expect(plane.assisted).toBe(true);
  });

  it('assisted: takes off with throttle and pulling back, like in manual', () => {
    const plane = new AirplaneSimulation();
    run(plane, ['KeyW'], 3);
    run(plane, ['ArrowDown'], 1.5);
    run(plane, [], 3);
    expect(plane.state.position.y).toBeGreaterThan(2);
  });

  it('assisted: a bank stays banked until the stick comes back, then the wings level', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    run(plane, ['ArrowRight'], 3);
    const rightOf = (): number => -new Vector3(0, 0, 1).applyQuaternion(plane.state.orientation).y;
    expect(Math.asin(rightOf()) / DEG).toBeGreaterThan(15);
    run(plane, [], 5);
    expect(Math.abs(Math.asin(rightOf())) / DEG).toBeLessThan(2);
  });

  it('assisted: pulling back with the motor off does not stall (angle of attack stays low)', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    const pressed = new Set(['KeyX', 'ArrowDown']);
    let maxAlpha = 0;
    for (let i = 0; i < 8 * 500; i++) {
      plane.step(pressed, PHYSICS_DT);
      const v = new Vector3().copy(plane.state.velocity).applyQuaternion(plane.state.orientation.clone().invert());
      maxAlpha = Math.max(maxAlpha, Math.atan2(-v.y, v.x));
    }
    expect(maxAlpha / DEG).toBeLessThan(9);
    expect(plane.infoLines().join(' ')).not.toContain('CRASHED');
  });

  it('assisted: with only [W] pressed it stays on the runway and does NOT take off by itself', () => {
    const plane = new AirplaneSimulation();
    run(plane, ['KeyW'], 3);
    run(plane, [], 12); // hands off, at full throttle, rolling on the runway
    expect(plane.state.position.y).toBeLessThan(0.2);
    expect(plane.state.position.x).toBeGreaterThan(20);
    expect(plane.infoLines().join(' ')).toContain('on the ground');
  });

  it('assisted: after taking off and releasing the stick, it holds the altitude (does not keep climbing)', () => {
    const plane = new AirplaneSimulation();
    run(plane, ['KeyW'], 3);
    run(plane, ['ArrowDown'], 1.5); // rotate and climb a little
    run(plane, [], 8); // let it settle
    const altitude = plane.state.position.y;
    run(plane, [], 10); // hands off, full throttle
    expect(Math.abs(plane.state.position.y - altitude)).toBeLessThan(1.5);
    expect(plane.state.position.y).toBeGreaterThan(2);
  });

  it('assisted: even at full throttle, hands off, in the air it keeps the altitude', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    run(plane, ['KeyW'], 3); // throttle to 100%
    run(plane, [], 10);
    const altitude = plane.state.position.y;
    run(plane, [], 10);
    expect(Math.abs(plane.state.position.y - altitude)).toBeLessThan(1.5);
  });

  it('assisted: with the throttle at zero it glides down and lands softly, without crashing', () => {
    const plane = new AirplaneSimulation();
    plane.handleKey('KeyF');
    run(plane, ['KeyX'], 40);
    expect(plane.infoLines().join(' ')).toContain('on the ground');
  });
});

describe('table of parts of each vehicle', () => {
  it('the quad shows its parts and the total in kg and lb', () => {
    const lines = new QuadSimulation().partLines;
    expect(lines[0]).toBe('Racing quad 5 inch');
    expect(lines.some((line) => line.startsWith('TOTAL') && line.includes('0.600') && line.includes('1.323'))).toBe(true);
  });

  it('the airplane shows its parts, the total and the static margin', () => {
    const lines = new AirplaneSimulation().partLines;
    expect(lines[0]).toBe('Trainer plane 1.2 m');
    expect(lines.some((line) => line.startsWith('TOTAL') && line.includes('1.000') && line.includes('2.205'))).toBe(true);
    expect(lines.at(-1)).toContain('Static margin');
  });

  it('the mass of each vehicle is the total of its file', () => {
    expect(new QuadSimulation().mass).toBeCloseTo(0.6, 6);
    expect(new AirplaneSimulation().mass).toBeCloseTo(1, 6);
  });
});
