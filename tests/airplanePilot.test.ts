import { describe, it, expect } from 'vitest';
import { AirplanePilot, STICK_SCALE, approach } from '../src/control/airplanePilot';

const DT = 1 / 60;

function hold(pilot: AirplanePilot, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  let controls = pilot.update(pressed, DT);
  for (let i = 1; i < Math.round(seconds / DT); i++) controls = pilot.update(pressed, DT);
  return controls;
}

describe('approach', () => {
  it('moves toward the target by at most rate * dt, without passing it', () => {
    expect(approach(0, 1, 2, 0.1)).toBeCloseTo(0.2, 9);
    expect(approach(0, 1, 2, 10)).toBe(1);
    expect(approach(1, -1, 4, 0.25)).toBeCloseTo(0, 9);
    expect(approach(0.5, 0.5, 4, 1)).toBe(0.5);
  });
});

describe('airplane pilot', () => {
  it('starts with everything at zero', () => {
    const controls = new AirplanePilot().update(new Set(), DT);
    expect(controls).toEqual({ throttle: 0, elevator: 0, aileron: 0, rudder: 0 });
  });

  it('[W] raises the throttle and it STAYS when the key is released', () => {
    const pilot = new AirplanePilot();
    const raised = hold(pilot, ['KeyW'], 1);
    expect(raised.throttle).toBeCloseTo(0.4, 1);
    const released = hold(pilot, [], 1);
    expect(released.throttle).toBeCloseTo(raised.throttle, 9);
  });

  it('[S] lowers the throttle, never below 0, and W never goes above 1', () => {
    const pilot = new AirplanePilot();
    expect(hold(pilot, ['KeyW'], 5).throttle).toBe(1);
    expect(hold(pilot, ['KeyS'], 5).throttle).toBe(0);
  });

  it('[X] cuts the throttle', () => {
    const pilot = new AirplanePilot();
    pilot.reset(0.8);
    expect(pilot.update(new Set(['KeyX']), DT).throttle).toBe(0);
  });

  it('arrow up pushes the stick forward (nose down), arrow down pulls it back (nose up)', () => {
    const pilot = new AirplanePilot();
    expect(hold(pilot, ['ArrowUp'], 1).elevator).toBeCloseTo(-STICK_SCALE.elevator, 9);
    expect(hold(pilot, ['ArrowDown'], 1).elevator).toBeCloseTo(STICK_SCALE.elevator, 9);
  });

  it('arrows left/right roll, A/D use the rudder', () => {
    const pilot = new AirplanePilot();
    expect(hold(pilot, ['ArrowRight'], 1).aileron).toBeCloseTo(STICK_SCALE.aileron, 9);
    expect(hold(pilot, ['ArrowLeft'], 1).aileron).toBeCloseTo(-STICK_SCALE.aileron, 9);
    expect(hold(pilot, ['KeyD'], 1).rudder).toBeCloseTo(STICK_SCALE.rudder, 9);
    expect(hold(pilot, ['KeyA'], 1).rudder).toBeCloseTo(-STICK_SCALE.rudder, 9);
  });

  it('the sticks move smoothly (not a jump) and come back to the center when released', () => {
    const pilot = new AirplanePilot();
    const first = pilot.update(new Set(['ArrowRight']), DT);
    expect(first.aileron).toBeGreaterThan(0);
    expect(first.aileron).toBeLessThan(STICK_SCALE.aileron / 2);
    hold(pilot, ['ArrowRight'], 1);
    expect(hold(pilot, [], 1).aileron).toBe(0);
  });

  it('two opposite keys cancel each other', () => {
    const pilot = new AirplanePilot();
    expect(hold(pilot, ['ArrowLeft', 'ArrowRight'], 1).aileron).toBe(0);
  });

  it('reset() sets the throttle and centers the sticks', () => {
    const pilot = new AirplanePilot();
    hold(pilot, ['ArrowRight', 'KeyD'], 1);
    pilot.reset(0.7);
    expect(pilot.update(new Set(), DT)).toEqual({ throttle: 0.7, elevator: 0, aileron: 0, rudder: 0 });
  });
});
