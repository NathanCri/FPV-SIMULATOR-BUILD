import type { Vector3 } from 'three';
import { MOTOR_COUNT } from '../physics/quadcopter';
import type { QuadParams } from '../physics/quadcopter';

export interface MixerCommand {
  thrust: number; // N, total thrust along the body +y axis
  // N·m, BODY frame: x = roll, y = yaw, z = pitch (see CONVENTIONS.md)
  torque: Vector3;
}

// The mixer is the inverse of thrustAndTorque(): it turns "I want this thrust
// and this torque" into the speed each motor must reach (rad/s, M1..M4).
//
// With T_i = kT·w_i², a = armLength/√2 and c = kQ/kT (X configuration):
//   F       = T1 + T2 + T3 + T4
//   τx / a  = T1 - T2 - T3 + T4
//   τz / a  = T1 + T2 - T3 - T4
//   τy / c  = T1 - T2 + T3 - T4
// Solving these four equations gives the thrust of each motor.
export function mix(params: QuadParams, command: MixerCommand): number[] {
  const a = params.armLength * Math.SQRT1_2;
  const c = params.torqueCoeff / params.thrustCoeff;

  const f = command.thrust;
  const roll = command.torque.x / a;
  const pitch = command.torque.z / a;
  const yaw = command.torque.y / c;

  const thrusts = [
    (f + roll + pitch + yaw) / 4, // M1 front-left
    (f - roll + pitch - yaw) / 4, // M2 front-right
    (f - roll - pitch + yaw) / 4, // M3 back-right
    (f + roll - pitch - yaw) / 4, // M4 back-left
  ];

  // A motor cannot push downward: negative thrust is clamped to zero.
  return thrusts
    .slice(0, MOTOR_COUNT)
    .map((thrust) => Math.sqrt(Math.max(thrust, 0) / params.thrustCoeff));
}