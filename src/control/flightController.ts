import { Vector3 } from 'three';
import type { Quaternion } from 'three';
import { AcroPilot, acroThrust } from './acro';
import { LOOK_MAX_TILT, LOOK_MIN_TILT_COS, LookControl } from './look';
import type { AnalogSticks } from './gamepad';
import { AttitudeController, createRacingGains, targetOrientation } from './attitude';
import type { AttitudeGains } from './attitude';
import { mix, mixAirmode } from './mixer';
import { MAX_TILT, PRECISION_KEY, PRECISION_SCALE, Pilot, collectiveThrust, scaleSticks, sticksFromKeys } from './pilot';
import type { Sticks } from './pilot';
import { DEFAULT_RATE_PROFILE, RATE_PROFILES, rateToStick, stickToRate } from './rates';
import type { RateProfile } from './rates';
import { rotorGroundGains } from '../physics/groundEffect';
import { createRacingMotor } from '../physics/motors';
import { bodyToWorld } from '../physics/rotation';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';

const BODY_UP = new Vector3(0, 1, 0);
const BODY_FORWARD = new Vector3(1, 0, 0);
// Acro with the mouse: turning the camera sideways also banks the drone into the turn, like a pilot who uses roll and
// yaw together. The bank follows the turning speed and goes back to level when the turn is over. It is only active
// while the mouse is turning the drone (and a moment after), when the arrow keys do not roll, and when the drone is
// not tilted far (a flip is never fought).
const BANK_PER_YAW_RATE = 0.1; // rad of bank for each rad/s of turn
const MAX_BANK = 0.45; // rad (26°)
const BANK_TIME = 0.15; // s, how fast the bank follows its target
const BANK_HOLD = 1.5; // s, how long the assist stays on after the mouse turned the drone
const BANK_ACTIVE_UP = 0.5; // the assist is on only while the top of the drone is at least this much up (cos of the tilt)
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
  look: LookControl | undefined = undefined; // mouse look (angle mode only): the mouse points the camera, the drone follows
  analog: AnalogSticks | undefined = undefined; // a game controller, when one is being used instead of the keys
  rateIndex = DEFAULT_RATE_PROFILE;
  // What the sticks are doing right now, for the picture of the sticks on the screen (the same axes as Sticks;
  // the throttle is -1..1 in both modes: in acro it is the lever, in angle mode the climb stick)
  shownSticks: Sticks = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };
  private bankHold = 0; // s left of the bank assist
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
    this.bankHold = 0;
    if (this.mode === 'angle') {
      this.mode = 'acro';
      if (vehicle.state.position.y > AIRBORNE_HEIGHT) this.acro.startHover();
      else this.acro.reset();
    } else {
      this.mode = 'angle';
      this.pilot.reset();
      const heading = headingOf(vehicle.state.orientation);
      if (heading !== undefined) this.pilot.heading = heading;
      this.look?.sync(this.pilot.heading); // the mouse starts looking where the drone looks
    }
  }

  // [L]: the mouse on or off, in either mode. In angle mode the mouse aims the camera and the drone follows;
  // in acro the mouse turns the drone (and so the camera that is fixed to it).
  toggleLook(vehicle: Vehicle) {
    this.bankHold = 0;
    if (this.look) {
      this.look = undefined;
      return;
    }
    this.look = new LookControl();
    const heading = headingOf(vehicle.state.orientation);
    this.look.sync(this.mode === 'angle' ? this.pilot.heading : (heading ?? 0));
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
    else if (this.look) this.pilot.update(scaleSticks(this.lookSticks(pressedKeys, dt), factor), dt);
    else this.pilot.update(scaleSticks(sticksFromKeys(pressedKeys), factor), dt);

    const { orientation, omega } = vehicle.state;
    const tiltCos = bodyToWorld(orientation, BODY_UP).y;
    // A centered stick holds the altitude, so the thrust the ground effect adds is taken
    // away again (in acro the lever is the exact thrust and the ground effect is felt)
    const gains = rotorGroundGains(this.params, vehicle.state.position, orientation, vehicle.state.velocity);
    const groundGain = gains.reduce((sum, gain) => sum + gain, 0) / gains.length;
    this.pilot.maxTilt = this.look ? LOOK_MAX_TILT : MAX_TILT;
    const minTiltCos = this.look ? LOOK_MIN_TILT_COS : undefined;
    const thrust = collectiveThrust(this.params, this.pilot.sticks.throttle, tiltCos, minTiltCos) / groundGain;

    this.shownSticks = { ...this.pilot.sticks };
    const target = targetOrientation(
      this.pilot.rollAngle,
      this.pilot.pitchAngle,
      this.pilot.heading,
    );
    const torque = this.attitude.update(orientation, omega, target, dt);
    return mix(this.params, { thrust, torque });
  }

  // The keys and the mouse together: W/S climb and the arrows still work; the yaw is the mouse's
  // (A/D turn the aim instead of the drone)
  private lookSticks(pressedKeys: ReadonlySet<string>, dt: number): Sticks {
    const look = this.look as LookControl;
    look.discardPending();
    look.turnByKeys(pressedKeys, dt);
    const keys = sticksFromKeys(pressedKeys);
    const mouse = look.sticks(this.pilot.heading, pressedKeys.has('ShiftLeft') || pressedKeys.has('ShiftRight'));
    const clamp = (value: number) => Math.min(Math.max(value, -1), 1);
    return {
      throttle: clamp(keys.throttle + mouse.throttle),
      roll: keys.roll,
      pitch: clamp(keys.pitch + mouse.pitch),
      yaw: mouse.yaw,
    };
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
    // The mouse turns the drone: yaw (around the body y axis) and pitch (around z), added to the sticks
    let mouseYaw = 0;
    let mousePitch = 0;
    let mouseRoll = 0;
    if (this.look) {
      const mouse = this.look.consumeRates(dt, rates.pitch.max, vehicle.state.omega.y, vehicle.state.omega.z);
      wanted.y += mouse.yaw;
      wanted.z += mouse.pitch;
      // bank into the turn (yaw + is to the left, roll + is to the right), and level again when the turn is over
      if (Math.abs(mouse.yaw) > 0.3) this.bankHold = BANK_HOLD;
      const q = vehicle.state.orientation;
      const right = bodyToWorld(q, new Vector3(0, 0, 1));
      const up = bodyToWorld(q, BODY_UP);
      if (this.bankHold > 0 && this.acro.roll === 0 && up.y > BANK_ACTIVE_UP) {
        const bank = -Math.asin(Math.min(Math.max(right.y, -1), 1));
        const target = Math.min(Math.max(-BANK_PER_YAW_RATE * vehicle.state.omega.y, -MAX_BANK), MAX_BANK);
        const rollRate = Math.min(Math.max((target - bank) / BANK_TIME, -rates.roll.max), rates.roll.max);
        wanted.x += rollRate;
        mouseRoll = rateToStick(rates.roll, rollRate);
      }
      this.bankHold = Math.max(this.bankHold - dt, 0);
      mouseYaw = rateToStick(rates.yaw, mouse.yaw);
      mousePitch = rateToStick(rates.pitch, mouse.pitch);
    }
    const torque = this.attitude.updateRate(vehicle.state.omega, wanted, dt);
    // The left button is full throttle, like [Shift]
    const level = this.look?.go ? 1 : this.acro.effectiveLevel(pressedKeys);
    const limit = (value: number) => Math.min(Math.max(value, -1), 1);
    this.shownSticks = {
      throttle: 2 * level - 1,
      roll: limit(this.acro.roll + mouseRoll),
      pitch: limit(this.acro.pitch + mousePitch),
      yaw: limit(this.acro.yaw + mouseYaw),
    };
    const thrust = acroThrust(this.params, this.maxMotorSpeed, level);
    return this.mixAcro(thrust, torque);
  }

  private mixAcro(thrust: number, torque: Vector3): number[] {
    const maxThrustPerMotor = this.params.thrustCoeff * this.maxMotorSpeed ** 2;
    return mixAirmode(this.params, { thrust, torque }, maxThrustPerMotor);
  }

  reset() {
    this.pilot.reset();
    this.look?.sync(0); // the new drone looks along +x, and so does the mouse
    this.bankHold = 0;
    this.acro.reset();
    this.attitude.reset();
  }
}
