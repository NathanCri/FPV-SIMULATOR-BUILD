import { Vector3 } from 'three';
import { AttitudeController, createRacingGains, targetOrientation } from './attitude';
import type { AttitudeGains } from './attitude';
import { mix } from './mixer';
import { Pilot, collectiveThrust, sticksFromKeys } from './pilot';
import { bodyToWorld } from '../physics/rotation';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';

const BODY_UP = new Vector3(0, 1, 0);

// The whole "flight computer": keys -> sticks -> target orientation and thrust
// -> attitude controller -> mixer -> target speed of each motor.
export class FlightController {
  readonly pilot = new Pilot();
  private params: QuadParams;
  private attitude: AttitudeController;

  constructor(params: QuadParams, gains: AttitudeGains = createRacingGains()) {
    this.params = params;
    this.attitude = new AttitudeController(gains, params.inertia);
  }

  // Returns the target speed (rad/s) of the motors M1..M4.
  update(
    vehicle: Vehicle,
    pressedKeys: ReadonlySet<string>,
    dt: number,
  ): number[] {
    this.pilot.update(sticksFromKeys(pressedKeys), dt);

    const { orientation, omega } = vehicle.state;
    const tiltCos = bodyToWorld(orientation, BODY_UP).y;
    const thrust = collectiveThrust(this.params, this.pilot.sticks.throttle, tiltCos);

    const target = targetOrientation(
      this.pilot.rollAngle,
      this.pilot.pitchAngle,
      this.pilot.heading,
    );
    const torque = this.attitude.update(orientation, omega, target, dt);
    return mix(this.params, { thrust, torque });
  }

  reset() {
    this.pilot.reset();
    this.attitude.reset();
  }
}