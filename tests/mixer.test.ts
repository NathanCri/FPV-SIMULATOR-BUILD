import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import { mix } from '../src/control/mixer';
import {
  createRacingQuad,
  hoverSpeed,
  thrustAndTorque,
} from '../src/physics/quadcopter';
import { GRAVITY } from '../src/physics/constants';

const quad = createRacingQuad();
const WEIGHT = quad.mass * GRAVITY;
const HOVER = hoverSpeed(quad);

// Helper: a command with the thrust of the weight (hover) and a given torque.
function command(torque: Vector3, thrust = WEIGHT) {
  return { thrust, torque };
}

describe('mixer', () => {
  it('a hover command makes the four motors run at the hover speed', () => {
    const speeds = mix(quad, command(new Vector3(0, 0, 0)));
    speeds.forEach((speed) => expect(speed).toBeCloseTo(HOVER, 8));
  });

  it('is the inverse of the physics: the motors produce exactly the command', () => {
    const torques = [
      new Vector3(0.02, 0, 0),
      new Vector3(0, 0, -0.03),
      new Vector3(0, 0.004, 0),
      new Vector3(0.01, -0.003, 0.02),
    ];
    for (const torque of torques) {
      for (const thrust of [WEIGHT, 1.5 * WEIGHT]) {
        const speeds = mix(quad, command(torque, thrust));
        const result = thrustAndTorque(quad, speeds);
        expect(result.force.y).toBeCloseTo(thrust, 8);
        expect(result.torque.x).toBeCloseTo(torque.x, 8);
        expect(result.torque.y).toBeCloseTo(torque.y, 8);
        expect(result.torque.z).toBeCloseTo(torque.z, 8);
      }
    }
  });

  it('a positive roll torque (bank right) speeds up the LEFT motors M1 and M4', () => {
    const [m1, m2, m3, m4] = mix(quad, command(new Vector3(0.02, 0, 0)));
    expect(m1).toBeGreaterThan(HOVER);
    expect(m4).toBeGreaterThan(HOVER);
    expect(m2).toBeLessThan(HOVER);
    expect(m3).toBeLessThan(HOVER);
  });

  it('a positive pitch torque (nose up) speeds up the FRONT motors M1 and M2', () => {
    const [m1, m2, m3, m4] = mix(quad, command(new Vector3(0, 0, 0.02)));
    expect(m1).toBeGreaterThan(HOVER);
    expect(m2).toBeGreaterThan(HOVER);
    expect(m3).toBeLessThan(HOVER);
    expect(m4).toBeLessThan(HOVER);
  });

  it('a positive yaw torque speeds up the diagonal M1 and M3', () => {
    const [m1, m2, m3, m4] = mix(quad, command(new Vector3(0, 0.004, 0)));
    expect(m1).toBeGreaterThan(HOVER);
    expect(m3).toBeGreaterThan(HOVER);
    expect(m2).toBeLessThan(HOVER);
    expect(m4).toBeLessThan(HOVER);
  });

  it('never asks a motor for negative thrust, and never returns NaN', () => {
    const extreme = mix(quad, command(new Vector3(0.5, 0.1, 0.5), 0));
    extreme.forEach((speed) => {
      expect(Number.isFinite(speed)).toBe(true);
      expect(speed).toBeGreaterThanOrEqual(0);
    });
    const negative = mix(quad, command(new Vector3(0, 0, 0), -5));
    expect(negative).toEqual([0, 0, 0, 0]);
  });
});