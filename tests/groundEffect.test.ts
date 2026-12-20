import { describe, expect, it } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { PHYSICS_DT } from '../src/physics/constants';
import {
  DEFAULT_PROPELLER_RADIUS,
  GROUND_EFFECT_FADE_SPEED,
  ROTOR_HEIGHT,
  groundEffectFactor,
  rotorGroundGains,
} from '../src/physics/groundEffect';
import { GROUND_CLEARANCE } from '../src/physics/ground';
import { createRacingQuad, createQuadState, hoverSpeed, stepQuad } from '../src/physics/quadcopter';

const R = DEFAULT_PROPELLER_RADIUS;
const quad = createRacingQuad();
const still = new Vector3();

describe('ground effect: the formula of Cheeseman and Bennett', () => {
  it('matches 1 / (1 - (R/4z)²)', () => {
    const z = 0.1;
    expect(groundEffectFactor(z, R)).toBeCloseTo(1 / (1 - (R / (4 * z)) ** 2), 12);
  });

  it('is about 7 % for a 5 inch quad sitting on its landing gear', () => {
    const gain = groundEffectFactor(GROUND_CLEARANCE + ROTOR_HEIGHT, R);
    expect(gain).toBeGreaterThan(1.05);
    expect(gain).toBeLessThan(1.1);
  });

  it('gets smaller with the height and is gone high up', () => {
    let last = Infinity;
    for (const z of [0.04, 0.06, 0.1, 0.2, 0.4, 1, 3]) {
      const gain = groundEffectFactor(z, R);
      expect(gain).toBeLessThan(last);
      expect(gain).toBeGreaterThanOrEqual(1);
      last = gain;
    }
    expect(groundEffectFactor(1, R) - 1).toBeLessThan(0.002);
    expect(groundEffectFactor(10, R)).toBeCloseTo(1, 4);
  });

  it('does not explode when the propeller touches the ground', () => {
    for (const z of [0, 0.001, -0.5]) {
      const gain = groundEffectFactor(z, R);
      expect(Number.isFinite(gain)).toBe(true);
      expect(gain).toBeLessThan(1.3);
    }
  });

  it('a bigger propeller feels it from higher up', () => {
    expect(groundEffectFactor(0.15, 0.127)).toBeGreaterThan(groundEffectFactor(0.15, 0.0635));
  });

  it('fades with the speed through the air: half gone at the fade speed', () => {
    const still = groundEffectFactor(0.06, R) - 1;
    const half = groundEffectFactor(0.06, R, 1, GROUND_EFFECT_FADE_SPEED) - 1;
    expect(half).toBeCloseTo(still / 2, 9);
    expect(groundEffectFactor(0.06, R, 1, 30) - 1).toBeLessThan(still * 0.02);
  });

  it('a propeller that pushes sideways or up has no cushion', () => {
    expect(groundEffectFactor(0.06, R, 0)).toBe(1);
    expect(groundEffectFactor(0.06, R, -1)).toBe(1);
    expect(groundEffectFactor(0.06, R, 0.5)).toBeLessThan(groundEffectFactor(0.06, R, 1));
  });
});

describe('ground effect on the quad', () => {
  it('on the ground all four propellers gain the same', () => {
    const gains = rotorGroundGains(quad, new Vector3(0, GROUND_CLEARANCE, 0), new Quaternion(), still);
    expect(gains[0]).toBeGreaterThan(1.05);
    for (const gain of gains) expect(gain).toBeCloseTo(gains[0]!, 12);
  });

  it('in the air there is none', () => {
    const gains = rotorGroundGains(quad, new Vector3(0, 5, 0), new Quaternion(), still);
    for (const gain of gains) expect(gain).toBeCloseTo(1, 4);
  });

  it('can be turned off', () => {
    const gains = rotorGroundGains({ ...quad, groundEffect: false }, new Vector3(0, 0.03, 0), new Quaternion(), still);
    expect(gains).toEqual([1, 1, 1, 1]);
  });

  it('a tilted quad has more thrust on the side that is closer to the ground', () => {
    const roll = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), 0.3); // right side down
    const gains = rotorGroundGains(quad, new Vector3(0, 0.12, 0), roll, still);
    // M2 and M3 are on the right (+z), M1 and M4 on the left
    expect(gains[1]).toBeGreaterThan(gains[0]!);
    expect(gains[2]).toBeGreaterThan(gains[3]!);
  });

  it('an upside down quad has no ground effect', () => {
    const flipped = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), Math.PI);
    const gains = rotorGroundGains(quad, new Vector3(0, 0.05, 0), flipped, still);
    for (const gain of gains) expect(gain).toBe(1);
  });

  it('the wind counts: the speed that matters is the speed through the air', () => {
    const moving = new Vector3(6, 0, 0);
    const position = new Vector3(0, 0.03, 0);
    const standingInTheWind = rotorGroundGains(quad, position, new Quaternion(), moving, moving); // same as the air
    const flyingThroughIt = rotorGroundGains(quad, position, new Quaternion(), moving);
    expect(standingInTheWind[0]).toBeGreaterThan(flyingThroughIt[0]!);
  });

  it('hover thrust close to the ground makes it climb; high up it does not', () => {
    const hover = hoverSpeed(quad);
    const speeds = [hover, hover, hover, hover];
    const low = createQuadState();
    low.position.set(0, GROUND_CLEARANCE, 0); // on its landing gear
    const high = createQuadState();
    high.position.set(0, 20, 0);
    const lowNext = stepQuad(quad, low, speeds, PHYSICS_DT);
    const highNext = stepQuad(quad, high, speeds, PHYSICS_DT);
    expect(lowNext.velocity.y).toBeGreaterThan(0);
    expect(Math.abs(highNext.velocity.y)).toBeLessThan(1e-5);
    // and the climb is about 7 % of the weight: a = 0.07 g
    expect(lowNext.velocity.y / PHYSICS_DT).toBeGreaterThan(0.05 * 9.81);
    expect(lowNext.velocity.y / PHYSICS_DT).toBeLessThan(0.1 * 9.81);
  });

  it('the same thrust gives the same push with the ground effect turned off', () => {
    const hover = hoverSpeed(quad);
    const state = createQuadState();
    state.position.set(0, 0.05, 0);
    const off = stepQuad({ ...quad, groundEffect: false }, state, [hover, hover, hover, hover], PHYSICS_DT);
    expect(Math.abs(off.velocity.y)).toBeLessThan(1e-9);
  });
});
