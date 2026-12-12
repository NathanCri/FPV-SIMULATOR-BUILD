export interface PidGains {
  kp: number;
  ki: number;
  kd: number;
}

// A PID controller for one axis: output = kp·e + ki·∫e dt + kd·de/dt.
export class Pid {
  private gains: PidGains;
  private integralLimit: number;
  private integral = 0;
  private previousError: number | undefined = undefined;

  // integralLimit: maximum size of the integral TERM (ki·∫e), in output units.
  // Without it the integral keeps growing while the output is saturated
  // ("windup") and the controller overshoots badly afterwards.
  constructor(gains: PidGains, integralLimit = Infinity) {
    this.gains = gains;
    this.integralLimit = integralLimit;
  }

  update(error: number, dt: number): number {
    this.integral += error * dt;
    if (this.gains.ki > 0) {
      const maxIntegral = this.integralLimit / this.gains.ki;
      this.integral = Math.min(Math.max(this.integral, -maxIntegral), maxIntegral);
    }

    // No derivative on the very first call: there is no previous error yet.
    const derivative =
      this.previousError === undefined ? 0 : (error - this.previousError) / dt;
    this.previousError = error;

    return (
      this.gains.kp * error +
      this.gains.ki * this.integral +
      this.gains.kd * derivative
    );
  }

  reset() {
    this.integral = 0;
    this.previousError = undefined;
  }
}