import { MOTOR_COUNT, createQuadState, stepQuad } from './quadcopter';
import type { QuadParams, QuadState } from './quadcopter';
import type { Vector3 } from 'three';
import { stepMotors } from './motors';
import type { MotorParams } from './motors';

// The quadcopter body plus the current speed of its four motors.
export interface Vehicle {
  state: QuadState;
  motorSpeeds: number[]; // rad/s, M1..M4
}

export function createVehicle(startSpeed = 0): Vehicle {
  return {
    state: createQuadState(),
    motorSpeeds: new Array<number>(MOTOR_COUNT).fill(startSpeed),
  };
}

// One physics step: the motors move toward their targets, then the body moves.
export function stepVehicle(
  params: QuadParams,
  motor: MotorParams,
  vehicle: Vehicle,
  motorTargets: readonly number[],
  dt: number,
  wind?: Vector3, // m/s, the speed of the air (world frame); default: no wind
): Vehicle {
  const motorSpeeds = stepMotors(motor, vehicle.motorSpeeds, motorTargets, dt);
  const state = stepQuad(params, vehicle.state, motorSpeeds, dt, wind);
  return { state, motorSpeeds };
}
