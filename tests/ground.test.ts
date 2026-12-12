import { describe, it, expect } from 'vitest';
import { GROUND_CLEARANCE, applyGround } from '../src/physics/ground';
import {
  createQuadState,
  createRacingQuad,
  hoverSpeed,
  stepQuad,
} from '../src/physics/quadcopter';
import { PHYSICS_DT } from '../src/physics/constants';

const quad = createRacingQuad();

describe('ground contact', () => {
  it('does not change a quad that is in the air', () => {
    const state = createQuadState();
    state.position.set(1, 2, 3);
    state.velocity.set(1, -2, 3);
    expect(applyGround(state, PHYSICS_DT)).toBe(state);
  });

  it('a falling quad stops on the ground and stays there', () => {
    let state = createQuadState();
    state.position.y = 1;
    for (let i = 0; i < 2 / PHYSICS_DT; i++) {
      state = applyGround(stepQuad(quad, state, [0, 0, 0, 0], PHYSICS_DT), PHYSICS_DT);
    }
    expect(state.position.y).toBeCloseTo(GROUND_CLEARANCE, 9);
    expect(state.velocity.y).toBeCloseTo(0, 9);
  });

  it('friction stops a quad that slides on the ground', () => {
    let state = createQuadState();
    state.position.y = GROUND_CLEARANCE;
    state.velocity.set(2, 0, -1);
    for (let i = 0; i < 1 / PHYSICS_DT; i++) {
      state = applyGround(stepQuad(quad, state, [0, 0, 0, 0], PHYSICS_DT), PHYSICS_DT);
    }
    expect(state.velocity.length()).toBeLessThan(0.01);
  });

  it('thrust bigger than the weight lifts the quad off the ground', () => {
    const k = 1.3 * hoverSpeed(quad);
    let state = createQuadState();
    state.position.y = GROUND_CLEARANCE;
    for (let i = 0; i < 1 / PHYSICS_DT; i++) {
      state = applyGround(stepQuad(quad, state, [k, k, k, k], PHYSICS_DT), PHYSICS_DT);
    }
    expect(state.position.y).toBeGreaterThan(0.5);
  });
});