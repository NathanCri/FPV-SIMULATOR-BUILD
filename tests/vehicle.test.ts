import { describe, it, expect } from 'vitest';
import { createVehicle, stepVehicle, type Vehicle } from '../src/physics/vehicle';
import { createRacingMotor } from '../src/physics/motors';
import { createRacingQuad, hoverSpeed } from '../src/physics/quadcopter';
import { PHYSICS_DT } from '../src/physics/constants';

const quad = { ...createRacingQuad(), groundEffect: false }; // free space: no ground below
const motor = createRacingMotor();
const HOVER = hoverSpeed(quad);

function run(vehicle: Vehicle, targets: number[], seconds: number): Vehicle {
  let current = vehicle;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) {
    current = stepVehicle(quad, motor, current, targets, PHYSICS_DT);
  }
  return current;
}

describe('vehicle: quadcopter body + motors with delay', () => {
  it('motors that already run at hover speed keep the quad hovering', () => {
    const start = createVehicle(HOVER);
    const end = run(start, [HOVER, HOVER, HOVER, HOVER], 5);
    expect(end.state.position.length()).toBeCloseTo(0, 6);
    expect(end.state.velocity.length()).toBeCloseTo(0, 6);
  });

  it('because of the motor delay, a quad starting from rest sinks at first', () => {
    const end = run(createVehicle(0), [HOVER, HOVER, HOVER, HOVER], 0.05);
    expect(end.state.velocity.y).toBeLessThan(0);
    // the motors are still catching up with the command
    expect(end.motorSpeeds[0]).toBeLessThan(HOVER);
  });

  it('the thrust follows a throttle change with a delay of about one time constant', () => {
    const k = 1.1;
    const end = run(
      createVehicle(HOVER),
      [HOVER * k, HOVER * k, HOVER * k, HOVER * k],
      motor.timeConstant,
    );
    const expected = HOVER + (HOVER * k - HOVER) * (1 - Math.exp(-1));
    expect(end.motorSpeeds[0]).toBeCloseTo(expected, 6);
  });
});
