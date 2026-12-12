import { describe, it, expect } from 'vitest';
import { stepFallWithDrag, terminalSpeed, type DragBody } from '../src/physics/fallWithDrag';
import { stepFreeFall } from '../src/physics/freeFall';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';

// A 1 kg sphere about 11 cm across (C_D of a sphere is about 0.47)
const body: DragBody = { mass: 1, area: 0.01, dragCoefficient: 0.47 };

describe('fall with air drag', () => {
  it('reaches the terminal speed v_t = sqrt(2mg / (rho S C_D))', () => {
    let state = { y: 0, vy: 0 };
    for (let i = 0; i < 40 / PHYSICS_DT; i++) {
      state = stepFallWithDrag(state, body, PHYSICS_DT);
    }
    expect(Math.abs(state.vy)).toBeCloseTo(terminalSpeed(body), 2);
  });

  it('never exceeds the terminal speed', () => {
    const vt = terminalSpeed(body);
    let state = { y: 0, vy: 0 };
    for (let i = 0; i < 40 / PHYSICS_DT; i++) {
      state = stepFallWithDrag(state, body, PHYSICS_DT);
      expect(Math.abs(state.vy)).toBeLessThanOrEqual(vt + 1e-9);
    }
  });

  it('with C_D = 0 it behaves exactly like the free fall', () => {
    const noDrag: DragBody = { ...body, dragCoefficient: 0 };
    let a = { y: 100, vy: 0 };
    let b = { y: 100, vy: 0 };
    for (let i = 0; i < 500; i++) {
      a = stepFallWithDrag(a, noDrag, PHYSICS_DT);
      b = stepFreeFall(b, PHYSICS_DT);
    }
    expect(a.vy).toBeCloseTo(b.vy, 10);
    expect(a.vy).toBeCloseTo(-GRAVITY, 5);
  });
});