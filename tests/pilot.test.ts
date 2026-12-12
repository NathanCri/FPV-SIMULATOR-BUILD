import { describe, it, expect } from 'vitest';
import {
  MAX_TILT,
  MAX_YAW_RATE,
  Pilot,
  collectiveThrust,
  sticksFromKeys,
} from '../src/control/pilot';
import { createRacingQuad } from '../src/physics/quadcopter';
import { GRAVITY } from '../src/physics/constants';

const quad = createRacingQuad();
const WEIGHT = quad.mass * GRAVITY;
const IDLE = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };

describe('keys to sticks', () => {
  it('no keys: all sticks centered', () => {
    expect(sticksFromKeys(new Set())).toEqual(IDLE);
  });

  it('W climbs, S descends, both cancel each other', () => {
    expect(sticksFromKeys(new Set(['KeyW'])).throttle).toBe(1);
    expect(sticksFromKeys(new Set(['KeyS'])).throttle).toBe(-1);
    expect(sticksFromKeys(new Set(['KeyW', 'KeyS'])).throttle).toBe(0);
  });

  it('Arrow Up flies forward (nose down), Arrow Down backward (nose up)', () => {
    expect(sticksFromKeys(new Set(['ArrowUp'])).pitch).toBe(-1);
    expect(sticksFromKeys(new Set(['ArrowDown'])).pitch).toBe(1);
  });

  it('Arrow Right banks right, Arrow Left banks left', () => {
    expect(sticksFromKeys(new Set(['ArrowRight'])).roll).toBe(1);
    expect(sticksFromKeys(new Set(['ArrowLeft'])).roll).toBe(-1);
  });

  it('A turns left (+), D turns right (-)', () => {
    expect(sticksFromKeys(new Set(['KeyA'])).yaw).toBe(1);
    expect(sticksFromKeys(new Set(['KeyD'])).yaw).toBe(-1);
  });
});

describe('pilot', () => {
  it('the sticks move gradually, not instantly', () => {
    const pilot = new Pilot();
    pilot.update({ ...IDLE, roll: 1 }, 0.1);
    expect(pilot.sticks.roll).toBeGreaterThan(0);
    expect(pilot.sticks.roll).toBeLessThan(1);
  });

  it('a full roll stick commands the maximum tilt', () => {
    const pilot = new Pilot();
    for (let i = 0; i < 100; i++) pilot.update({ ...IDLE, roll: 1 }, 0.01);
    expect(pilot.rollAngle).toBeCloseTo(MAX_TILT, 10);
    expect(pilot.pitchAngle).toBeCloseTo(0, 10);
  });

  it('holding the yaw stick keeps turning the target heading', () => {
    const pilot = new Pilot();
    for (let i = 0; i < 100; i++) pilot.update({ ...IDLE, yaw: 1 }, 0.01);
    expect(pilot.heading).toBeGreaterThan(0.8 * MAX_YAW_RATE);
    expect(pilot.heading).toBeLessThan(MAX_YAW_RATE);
  });

  it('reset centers everything', () => {
    const pilot = new Pilot();
    pilot.update({ ...IDLE, yaw: 1, roll: 1 }, 0.5);
    pilot.reset();
    expect(pilot.sticks).toEqual(IDLE);
    expect(pilot.heading).toBe(0);
  });
});

describe('collective thrust (altitude assist)', () => {
  it('a centered throttle, level: thrust equals the weight', () => {
    expect(collectiveThrust(quad, 0, 1)).toBeCloseTo(WEIGHT, 10);
  });

  it('full throttle gives 50 % more thrust than the weight, full down 50 % less', () => {
    expect(collectiveThrust(quad, 1, 1)).toBeCloseTo(1.5 * WEIGHT, 10);
    expect(collectiveThrust(quad, -1, 1)).toBeCloseTo(0.5 * WEIGHT, 10);
  });

  it('when tilted, the thrust grows by 1/cos(tilt) to keep the altitude', () => {
    expect(collectiveThrust(quad, 0, Math.cos(Math.PI / 4))).toBeCloseTo(
      WEIGHT / Math.cos(Math.PI / 4),
      10,
    );
  });

  it('the compensation is limited to twice the weight', () => {
    expect(collectiveThrust(quad, 0, 0.5)).toBeCloseTo(2 * WEIGHT, 10);
    expect(collectiveThrust(quad, 0, 0.05)).toBeCloseTo(2 * WEIGHT, 10);
  });
});