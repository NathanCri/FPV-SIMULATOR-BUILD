import type { Vector3 } from 'three';
import { MOTORS, MOTOR_COUNT } from '../physics/quadcopter';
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

  if (params.motorPositions) return mixGeneral(params, command);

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

// The same thing for motors in any position (for example, a quad whose center of
// mass is not exactly in the middle). The four equations become a 4x4 system
//   A · thrusts = [F, τx, τz, τy]
// where the columns of A come from the position of each motor, and we solve it.
function mixGeneral(params: QuadParams, command: MixerCommand): number[] {
  const positions = params.motorPositions ?? [];
  const c = params.torqueCoeff / params.thrustCoeff;
  const rows: number[][] = [[], [], [], []];
  MOTORS.forEach((motor, i) => {
    const position = positions[i];
    if (!position) throw new Error('motorPositions needs one position for each motor');
    rows[0]?.push(1);
    rows[1]?.push(-position.z); // τx = Σ -z·T
    rows[2]?.push(position.x); //  τz = Σ  x·T
    rows[3]?.push(motor.reactionSign * c); // τy = Σ ±c·T
  });
  const wanted = [command.thrust, command.torque.x, command.torque.z, command.torque.y];
  const thrusts = solveLinearSystem(rows, wanted);
  return thrusts.map((thrust) => Math.sqrt(Math.max(thrust, 0) / params.thrustCoeff));
}

// Gaussian elimination with partial pivoting, for a small square system.
export function solveLinearSystem(matrix: readonly (readonly number[])[], values: readonly number[]): number[] {
  const n = values.length;
  const m = matrix.map((row, i) => [...row, values[i] ?? 0]);
  for (let column = 0; column < n; column++) {
    let pivot = column;
    for (let row = column + 1; row < n; row++) {
      if (Math.abs(m[row]?.[column] ?? 0) > Math.abs(m[pivot]?.[column] ?? 0)) pivot = row;
    }
    const pivotRow = m[pivot];
    const columnRow = m[column];
    if (!pivotRow || !columnRow || Math.abs(pivotRow[column] ?? 0) < 1e-12) {
      throw new Error('The motors cannot control the quad: the system has no solution');
    }
    m[pivot] = columnRow;
    m[column] = pivotRow;
    for (let row = column + 1; row < n; row++) {
      const target = m[row];
      if (!target) continue;
      const factor = (target[column] ?? 0) / (pivotRow[column] ?? 1);
      for (let k = column; k <= n; k++) target[k] = (target[k] ?? 0) - factor * (pivotRow[k] ?? 0);
    }
  }
  const result = new Array<number>(n).fill(0);
  for (let row = n - 1; row >= 0; row--) {
    const current = m[row];
    if (!current) continue;
    let sum = current[n] ?? 0;
    for (let k = row + 1; k < n; k++) sum -= (current[k] ?? 0) * (result[k] ?? 0);
    result[row] = sum / (current[row] ?? 1);
  }
  return result;
}
