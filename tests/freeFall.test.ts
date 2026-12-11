import { describe, it, expect } from 'vitest';
import { stepFreeFall } from '../src/physics/freeFall';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';

function simulate(seconds: number, dt: number) {
  let state = { y: 100, vy: 0 };
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    state = stepFreeFall(state, dt);
  }
  return state;
}

describe('free fall (no air)', () => {
  it('after 1 s: speed is 9.81 m/s downward and it fell about 4.905 m', () => {
    const state = simulate(1, PHYSICS_DT);
    expect(state.vy).toBeCloseTo(-GRAVITY, 5);
    expect(100 - state.y).toBeCloseTo(4.905, 1); // tolerance 0.05 m
  });

  it('speed after 1 s does not depend on the step size', () => {
    const state = simulate(1, 1 / 60);
    expect(state.vy).toBeCloseTo(-GRAVITY, 5);
  });
});