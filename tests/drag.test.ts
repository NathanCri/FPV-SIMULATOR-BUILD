import { describe, it, expect } from 'vitest';
import {
  createQuadState,
  createRacingQuad,
  hoverSpeed,
  stepQuad,
  withAirDrag,
  type QuadParams,
  type QuadState,
} from '../src/physics/quadcopter';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';

const base = { ...createRacingQuad(), groundEffect: false }; // free space: no ground below
const HOVER = hoverSpeed(base);
const HOVER_SPEEDS = [HOVER, HOVER, HOVER, HOVER];
const MOTORS_OFF = [0, 0, 0, 0];

function simulate(
  params: QuadParams,
  state: QuadState,
  speeds: number[],
  seconds: number,
): QuadState {
  let current = state;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) {
    current = stepQuad(params, current, speeds, PHYSICS_DT);
  }
  return current;
}

describe('air drag on the quadcopter', () => {
  it('withAirDrag keeps the other parameters and adds the drag', () => {
    const dragged = withAirDrag(base);
    expect(dragged.mass).toBe(base.mass);
    expect(dragged.linearDrag).toBeGreaterThan(0);
    expect(dragged.quadraticDrag).toBeGreaterThan(0);
    expect(base.linearDrag).toBeUndefined(); // the original quad has no drag
  });

  it('quadratic drag: a falling quad reaches v_t = sqrt(m g / c2)', () => {
    const c2 = 0.02;
    const params: QuadParams = { ...base, quadraticDrag: c2 };
    const end = simulate(params, createQuadState(), MOTORS_OFF, 60);
    const terminal = Math.sqrt((base.mass * GRAVITY) / c2);
    expect(-end.velocity.y).toBeCloseTo(terminal, 2);
  });

  it('linear drag: a falling quad reaches v_t = m g / c1', () => {
    const c1 = 0.6;
    const params: QuadParams = { ...base, linearDrag: c1 };
    const end = simulate(params, createQuadState(), MOTORS_OFF, 30);
    expect(-end.velocity.y).toBeCloseTo((base.mass * GRAVITY) / c1, 2);
  });

  it('a hovering quad that is moving slows down and stops', () => {
    const params = withAirDrag(base);
    const start = createQuadState();
    start.velocity.set(5, 0, 0);
    const after1 = simulate(params, start, HOVER_SPEEDS, 1);
    expect(after1.velocity.x).toBeLessThan(5);
    expect(after1.velocity.x).toBeGreaterThan(0); // slows down, never reverses
    const after20 = simulate(params, start, HOVER_SPEEDS, 20);
    expect(after20.velocity.length()).toBeLessThan(0.01);
  });

  it('drag only opposes the velocity: it never changes the direction', () => {
    const params = withAirDrag(base);
    const start = createQuadState();
    start.velocity.set(3, 0, 4);
    const end = simulate(params, start, HOVER_SPEEDS, 2);
    expect(end.velocity.x / end.velocity.z).toBeCloseTo(3 / 4, 6);
    expect(end.velocity.y).toBeCloseTo(0, 9);
  });

  it('without drag, a moving quad keeps its speed forever (vacuum)', () => {
    const start = createQuadState();
    start.velocity.set(5, 0, 0);
    const end = simulate(base, start, HOVER_SPEEDS, 5);
    expect(end.velocity.x).toBeCloseTo(5, 9);
    expect(end.velocity.y).toBeCloseTo(0, 9);
    expect(end.velocity.z).toBeCloseTo(0, 9);
  });
});
