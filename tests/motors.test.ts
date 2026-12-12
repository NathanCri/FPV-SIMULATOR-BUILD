import { describe, it, expect } from 'vitest';
import {
  createRacingMotor,
  stepMotor,
  stepMotors,
} from '../src/physics/motors';
import { PHYSICS_DT } from '../src/physics/constants';

const motor = createRacingMotor();

// Runs one motor toward a target for the given time.
function run(target: number, seconds: number, dt: number, start = 0): number {
  let speed = start;
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    speed = stepMotor(motor, speed, target, dt);
  }
  return speed;
}

describe('motor with delay (first-order lag)', () => {
  it('after one time constant it covers 63.2 % of the speed change', () => {
    const speed = run(1000, motor.timeConstant, PHYSICS_DT);
    expect(speed).toBeCloseTo(1000 * (1 - Math.exp(-1)), 6);
  });

  it('after five time constants it is practically at the target', () => {
    const speed = run(1000, 5 * motor.timeConstant, PHYSICS_DT);
    expect(speed).toBeGreaterThan(990);
    expect(speed).toBeLessThanOrEqual(1000);
  });

  it('never overshoots the target', () => {
    let speed = 0;
    for (let i = 0; i < 2000; i++) {
      speed = stepMotor(motor, speed, 1000, PHYSICS_DT);
      expect(speed).toBeLessThanOrEqual(1000);
    }
  });

  it('the result does not depend on the step size', () => {
    const fine = run(1000, 0.03, 0.001);
    const coarse = run(1000, 0.03, 0.003);
    expect(fine).toBeCloseTo(coarse, 6);
  });

  it('the target is limited to the motor range [0, maxSpeed]', () => {
    const up = run(10 * motor.maxSpeed, 1, PHYSICS_DT);
    expect(up).toBeCloseTo(motor.maxSpeed, 3);
    const down = run(-500, 1, PHYSICS_DT, 1000);
    expect(down).toBeCloseTo(0, 3);
  });

  it('stepMotors moves each motor toward its own target', () => {
    const speeds = stepMotors(motor, [0, 0, 1000, 1000], [1000, 0, 1000, 0], 0.01);
    expect(speeds[0]).toBeGreaterThan(0);
    expect(speeds[1]).toBe(0);
    expect(speeds[2]).toBeCloseTo(1000, 6);
    expect(speeds[3]).toBeLessThan(1000);
  });
});