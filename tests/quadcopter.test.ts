import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import {
  createQuadState,
  createRacingQuad,
  hoverSpeed,
  stepQuad,
  thrustAndTorque,
  type QuadState,
} from '../src/physics/quadcopter';
import { quatFromAxisAngle } from '../src/physics/rotation';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';

const quad = { ...createRacingQuad(), groundEffect: false }; // free space: no ground below
const HOVER = hoverSpeed(quad);

// Builds the four motor speeds: M1 front-left, M2 front-right,
// M3 back-right, M4 back-left.
function speeds(m1: number, m2: number, m3: number, m4: number): number[] {
  return [m1, m2, m3, m4];
}

function simulate(
  state: QuadState,
  motorSpeeds: number[],
  seconds: number,
): QuadState {
  let current = state;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) {
    current = stepQuad(quad, current, motorSpeeds, PHYSICS_DT);
  }
  return current;
}

describe('quadcopter thrust and torque', () => {
  it('at hover speed the total thrust equals the weight', () => {
    const { force } = thrustAndTorque(quad, speeds(HOVER, HOVER, HOVER, HOVER));
    expect(force.y).toBeCloseTo(quad.mass * GRAVITY, 10);
  });

  it('equal motor speeds give no torque (reaction torques cancel)', () => {
    const { torque } = thrustAndTorque(quad, speeds(HOVER, HOVER, HOVER, HOVER));
    expect(torque.length()).toBeCloseTo(0, 12);
  });

  it('more thrust on the right motors banks the quad to the LEFT (torque x < 0)', () => {
    const d = 20;
    const { torque } = thrustAndTorque(
      quad,
      speeds(HOVER - d, HOVER + d, HOVER + d, HOVER - d),
    );
    expect(torque.x).toBeLessThan(0);
    expect(torque.z).toBeCloseTo(0, 10);
    expect(torque.y).toBeCloseTo(0, 10);
  });

  it('more thrust on the front motors pitches the nose UP (torque z > 0)', () => {
    const d = 20;
    const { torque } = thrustAndTorque(
      quad,
      speeds(HOVER + d, HOVER + d, HOVER - d, HOVER - d),
    );
    expect(torque.z).toBeGreaterThan(0);
    expect(torque.x).toBeCloseTo(0, 10);
    expect(torque.y).toBeCloseTo(0, 10);
  });

  it('speeding up the diagonal M1+M3 turns the quad around +y (torque y > 0)', () => {
    const d = 20;
    const { torque } = thrustAndTorque(
      quad,
      speeds(HOVER + d, HOVER - d, HOVER + d, HOVER - d),
    );
    expect(torque.y).toBeGreaterThan(0);
    expect(torque.x).toBeCloseTo(0, 10);
    expect(torque.z).toBeCloseTo(0, 10);
  });
});

describe('quadcopter flight (test 3: hover)', () => {
  it('hovers in place with thrust equal to weight', () => {
    const start = createQuadState();
    start.position.set(0, 10, 0);
    const end = simulate(start, speeds(HOVER, HOVER, HOVER, HOVER), 5);
    expect(end.position.y).toBeCloseTo(10, 6);
    expect(end.velocity.length()).toBeCloseTo(0, 6);
    expect(end.omega.length()).toBeCloseTo(0, 6);
  });

  it('with the motors off it falls like a free fall', () => {
    const end = simulate(createQuadState(), speeds(0, 0, 0, 0), 1);
    expect(end.velocity.y).toBeCloseTo(-GRAVITY, 5);
  });

  it('10 % more motor speed gives 21 % more thrust: it climbs', () => {
    const k = 1.1;
    const end = simulate(
      createQuadState(),
      speeds(HOVER * k, HOVER * k, HOVER * k, HOVER * k),
      1,
    );
    // acceleration = (k² - 1) * g
    expect(end.velocity.y).toBeCloseTo((k * k - 1) * GRAVITY, 5);
  });

  it('a tilted quad accelerates sideways: a = g·sin(angle) and loses height', () => {
    const angle = Math.PI / 6; // 30 degrees of roll
    const start = createQuadState();
    start.orientation = quatFromAxisAngle(new Vector3(1, 0, 0), angle);
    const one = stepQuad(quad, start, speeds(HOVER, HOVER, HOVER, HOVER), PHYSICS_DT);
    expect(one.velocity.z / PHYSICS_DT).toBeCloseTo(GRAVITY * Math.sin(angle), 6);
    expect(one.velocity.y / PHYSICS_DT).toBeCloseTo(GRAVITY * (Math.cos(angle) - 1), 6);
    expect(one.velocity.x).toBeCloseTo(0, 10);
  });

  it('an unbalanced thrust makes the quad roll to the left over time', () => {
    const d = 20;
    const end = simulate(
      createQuadState(),
      speeds(HOVER - d, HOVER + d, HOVER + d, HOVER - d),
      0.1,
    );
    expect(end.omega.x).toBeLessThan(0);
  });
});
