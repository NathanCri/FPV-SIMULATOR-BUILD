// A simple brushless motor + propeller: it cannot change speed instantly.
export interface MotorParams {
  maxSpeed: number; // rad/s
  timeConstant: number; // s, time to cover 63 % of a speed change
}

// Typical 5 inch racing motor: about 28,600 rpm at full power.
export function createRacingMotor(): MotorParams {
  return { maxSpeed: 3000, timeConstant: 0.03 };
}

// First-order lag: d(speed)/dt = (target - speed) / timeConstant.
// Exact solution for a constant target, so the result does not depend on dt.
export function stepMotor(
  motor: MotorParams,
  speed: number,
  target: number,
  dt: number,
): number {
  const goal = Math.min(Math.max(target, 0), motor.maxSpeed);
  const blend = 1 - Math.exp(-dt / motor.timeConstant);
  return speed + (goal - speed) * blend;
}

export function stepMotors(
  motor: MotorParams,
  speeds: readonly number[],
  targets: readonly number[],
  dt: number,
): number[] {
  return speeds.map((speed, i) => stepMotor(motor, speed, targets[i] ?? 0, dt));
}