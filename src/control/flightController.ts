import { Vector3 } from 'three';
import type { Quaternion } from 'three';
import { AcroPilot, acroThrust } from './acro';
import type { AnalogSticks } from './gamepad';
import { AttitudeController, createRacingGains, targetOrientation } from './attitude';
import type { AttitudeGains } from './attitude';
import { mix, mixAirmode } from './mixer';
import { PRECISION_KEY, PRECISION_SCALE, Pilot, collectiveThrust, scaleSticks, sticksFromKeys } from './pilot';
import { DEFAULT_RATE_PROFILE, RATE_PROFILES, stickToRate } from './rates';
import type { RateProfile } from './rates';
import { rotorGroundGains } from '../physics/groundEffect';
import { createRacingMotor } from '../physics/motors';
import { bodyToWorld } from '../physics/rotation';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';

const BODY_UP = new Vector3(0, 1, 0);
const BODY_FORWARD = new Vector3(1, 0, 0);
const AIRBORNE_HEIGHT = 0.3; // m: higher than this when [M] is pressed, the drone is flying (not on the ground)

// Angle mode: the sticks ask for a tilt and the drone levels itself when you let go.
// Acro mode: the sticks ask for a turning SPEED and the drone stays wherever you leave it.
export type FlightMode = 'angle' | 'acro';

// The direction the drone is facing, seen from above (rad around +y). When the nose points
// almost straight up or down it does not say anything, so the top of the drone is used (it
// leans toward the front when the nose goes down). Returns undefined if neither says it.
export function headingOf(orientation: Quaternion): number | undefined {
  const nose = bodyToWorld(orientation, BODY_FORWARD);
  if (Math.hypot(nose.x, nose.z) > 0.2) return Math.atan2(-nose.z, nose.x);
  const top = bodyToWorld(orientation, BODY_UP).multiplyScalar(nose.y < 0 ? 1 : -1);
  if (Math.hypot(top.x, top.z) > 0.2) return Math.atan2(-top.z, top.x);
  return undefined;
}

// The whole "flight computer": keys -> sticks -> target orientation (angle mode) or
// target rates (acro mode) and thrust -> attitude controller -> mixer -> target speed
// of each motor.
export class FlightController {
  readonly pilot = new Pilot();
  readonly acro = new AcroPilot();
  mode: FlightMode = 'angle';
  precision = false; // the precision key is held (for the screen)
  analog: AnalogSticks | undefined = undefined; // a game controller, when one is being used instead of the keys
  rateIndex = DEFAULT_RATE_PROFILE;
  private params: QuadParams;
  private maxMotorSpeed: number;
  private attitude: AttitudeController;

  constructor(
    params: QuadParams,
    gains: AttitudeGains = createRacingGains(),
    maxMotorSpeed: number = createRacingMotor().maxSpeed,
  ) {
    this.params = params;
    this.maxMotorSpeed = maxMotorSpeed;
    this.attitude = new AttitudeController(gains, params.inertia);
  }

  get rates(): RateProfile {
    return RATE_PROFILES[this.rateIndex] ?? (RATE_PROFILES[DEFAULT_RATE_PROFILE] as RateProfile);
  }

  nextRates() {
    this.rateIndex = (this.rateIndex + 1) % RATE_PROFILES.length;
  }

  // [M]: angle <-> acro. Going to acro in the air keeps the throttle at the hover
  // position; going back to angle mode makes the drone level itself again (a good way
  // to recover from a dive), keeping the direction it is looking at.
  toggleMode(vehicle: Vehicle) {
    this.attitude.reset();
    if (this.mode === 'angle') {
      this.mode = 'acro';
      if (vehicle.state.position.y > AIRBORNE_HEIGHT) this.acro.startHover();
      else this.acro.reset();
    } else {
      this.mode = 'angle';
      this.pilot.reset();
      const heading = headingOf(vehicle.state.orientation);
      if (heading !== undefined) this.pilot.heading = heading;
    }
  }

  // Returns the target speed (rad/s) of the motors M1..M4.
  update(
    vehicle: Vehicle,
    pressedKeys: ReadonlySet<string>,
    dt: number,
  ): number[] {
    this.precision = pressedKeys.has(PRECISION_KEY);
    if (this.mode === 'acro') return this.updateAcro(vehicle, pressedKeys, dt);
    return this.updateAngle(vehicle, pressedKeys, dt);
  }

  private updateAngle(vehicle: Vehicle, pressedKeys: ReadonlySet<string>, dt: number): number[] {
    const factor = this.precision ? PRECISION_SCALE : 1;
    if (this.analog) this.pilot.setDirect(scaleSticks(this.analog, factor), dt);
    else this.pilot.update(scaleSticks(sticksFromKeys(pressedKeys), factor), dt);

    const { orientation, omega } = vehicle.state;
    const tiltCos = bodyToWorld(orientation, BODY_UP).y;
    // A centered stick holds the altitude, so the thrust the ground effect adds is taken
    // away again (in acro the lever is the exact thrust and the ground effect is felt)
    const gains = rotorGroundGains(this.params, vehicle.state.position, orientation, vehicle.state.velocity);
    const groundGain = gains.reduce((sum, gain) => sum + gain, 0) / gains.length;
    const thrust = collectiveThrust(this.params, this.pilot.sticks.throttle, tiltCos) / groundGain;

    const target = targetOrientation(
      this.pilot.rollAngle,
      this.pilot.pitchAngle,
      this.pilot.heading,
    );
    const torque = this.attitude.update(orientation, omega, target, dt);
    return mix(this.params, { thrust, torque });
  }

  private updateAcro(vehicle: Vehicle, pressedKeys: ReadonlySet<string>, dt: number): number[] {
    if (this.analog) this.acro.updateAnalog(scaleSticks(this.analog, this.precision ? PRECISION_SCALE : 1));
    else this.acro.update(pressedKeys, dt, this.precision);
    const rates = this.rates;
    // The sticks give rates around the BODY axes: roll = x, yaw = y, pitch = z
    const wanted = new Vector3(
      stickToRate(rates.roll, this.acro.roll),
      stickToRate(rates.yaw, this.acro.yaw),
      stickToRate(rates.pitch, this.acro.pitch),
    );
    const torque = this.attitude.updateRate(vehicle.state.omega, wanted, dt);
    const thrust = acroThrust(this.params, this.maxMotorSpeed, this.acro.effectiveLevel(pressedKeys));
    return this.mixAcro(thrust, torque);
  }

  private mixAcro(thrust: number, torque: Vector3): number[] {
    const maxThrustPerMotor = this.params.thrustCoeff * this.maxMotorSpeed ** 2;
    return mixAirmode(this.params, { thrust, torque }, maxThrustPerMotor);
  }

  reset() {
    this.pilot.reset();
    this.acro.reset();
    this.attitude.reset();
  }
}
