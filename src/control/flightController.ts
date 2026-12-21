import { Vector3 } from 'three';
import type { Quaternion } from 'three';
import { equalizeInflow } from '../physics/propellerInflow';
import { AcroPilot, FEEL_CURRENT, FEEL_REFERENCE, acroThrust, directThrust, type KeyFeel } from './acro';
import { LOOK_MAX_TILT, LOOK_MIN_TILT_COS, LookControl } from './look';
import type { AnalogSticks } from './gamepad';
import { AttitudeController, createRacingGains, targetOrientation } from './attitude';
import type { AttitudeGains } from './attitude';
import { mix, mixAirmode } from './mixer';
import { MouseStick } from './mouseStick';
import { MAX_TILT, MIN_TILT_COS, PRECISION_KEY, PRECISION_SCALE, Pilot, RADIO_PRECISION_KEYS, collectiveThrust, scaleSticks, sticksFromGameKeys, sticksFromKeys } from './pilot';
import type { Sticks } from './pilot';
import { DEFAULT_RATE_PROFILE, RATE_PROFILES, rateToStick, stickToRate } from './rates';
import type { RateProfile } from './rates';
import { GRAVITY } from '../physics/constants';
import { rotorGroundGains } from '../physics/groundEffect';
import { createRacingMotor } from '../physics/motors';
import { bodyToWorld } from '../physics/rotation';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';

// Game and radio keys: the climb keys ask for a climb SPEED, not a thrust, and with no key the drone holds its height (the
// vertical speed goes to zero), so [W] never makes it climb or sink and the height stays where you left it.
const LOOK_TOP_SPEED = 22; // m/s, with the mouse look the tilt goes to zero at this speed
const LOOK_TOP_SPEED_BOOST = 30; // m/s, with [Shift]
const LOOK_SPEED_SOFTNESS = 0.3; // the tilt starts to shrink this share of the top speed before it
const CLIMB_SPEED = 5; // m/s, [Space]
const DESCENT_SPEED = 4; // m/s, [Ctrl]
const CLIMB_GAIN = 3; // 1/s, how hard the vertical speed is pulled to the wanted one
const MAX_CLIMB_ACCEL = 8; // m/s², the most the drone asks to go up (the weight is 9.81)
const MAX_SINK_ACCEL = 5; // m/s², the most it takes off the weight to go down
const CLIMB_INTEGRAL_GAIN = 2.5; // 1/s², it takes away the steady error that is left (a missing bit of thrust)
const MAX_CLIMB_INTEGRAL = 6; // m/s²
const CLIMB_INTEGRAL_LEAK = 0.4; // s, with no key the integral goes away (the thrust loss with the speed is added by the feed-forward)
const FLARE_HEIGHT = 4; // m, below this [Ctrl] slows down so that the drone lands softly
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
// Horizon mode: the rate sticks of acro plus a push back to level that fades out as the stick goes away from the
// center (at a full stick it is pure acro, so flips work; with the sticks centered the drone levels itself)
const HORIZON_LEVEL_GAIN = 5; // 1/s: turning speed per rad of tilt
const HORIZON_MAX_LEVEL_RATE = 4; // rad/s
// Position hold: with the pitch and roll sticks centered the drone brakes (the wanted ground speed is zero) and then
// holds the place where it stopped. A speed loop (with an integral that pushes against the wind) makes the tilt.
const HOLD_LATCH_SPEED = 0.4; // m/s: slower than this after braking, the place is saved
const HOLD_LATCH_TIME = 3; // s: in a strong wind it may never be that slow: the place is saved after this long
const HOLD_POSITION_GAIN = 0.8; // 1/s: wanted speed per meter away from the saved place
const HOLD_MAX_SPEED = 3; // m/s: the fastest it goes back to the saved place
const HOLD_SPEED_GAIN = 2.5; // 1/s: wanted acceleration per m/s of speed error
const HOLD_INTEGRAL_GAIN = 1; // 1/s²
const HOLD_MAX_INTEGRAL = 2.5; // m/s²
const HOLD_MAX_ACCEL = GRAVITY * Math.tan((35 * Math.PI) / 180); // m/s²: the most tilt it asks for is 35° (a wind pushes hard)
const HOLD_STICK_LIMIT = 0.05; // a pitch or roll stick further than this takes the control back
const AIRBORNE_HEIGHT = 0.3; // m: higher than this when [M] is pressed, the drone is flying (not on the ground)

// Angle mode: the sticks ask for a tilt and the drone levels itself when you let go.
// Acro mode: the sticks ask for a turning SPEED and the drone stays wherever you leave it.
// Horizon: acro that levels itself when the sticks are centered. Position hold: angle mode that holds its place.
export type FlightMode = 'angle' | 'acro' | 'horizon' | 'poshold';
// The order of [M] with the radio keys, the same as the keys [1] [2] [3] [4]
export const FLIGHT_MODES: readonly FlightMode[] = ['acro', 'angle', 'horizon', 'poshold'];
export const FLIGHT_MODE_NAMES: Record<FlightMode, string> = {
  acro: 'acro mode',
  angle: 'angle mode',
  horizon: 'horizon mode',
  poshold: 'position hold',
};
// The keys: 'classic' ([W/S] climb, [A/D] turn, arrows fly), 'game' (the pattern of a first person game:
// [W/A/S/D] fly forward / left / back / right, [Space] up, [Ctrl] down, arrows turn and tilt the camera) or
// 'radio' (the pattern of the FPV games: [W/S] throttle with the hover when you let go, [A/D] yaw, arrows and
// MOUSE pitch / roll, [Shift] precision, [X] throttle to zero, [Space] arm / disarm, [1] acro, [2] angle)
export type KeyScheme = 'classic' | 'game' | 'radio';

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
  scheme: KeyScheme = 'classic'; // the keys (in 'classic' and 'game' acro keeps its own)
  precision = false; // the precision key is held (for the screen)
  look: LookControl | undefined = undefined; // mouse look (angle mode only): the mouse points the camera, the drone follows
  analog: AnalogSticks | undefined = undefined; // a game controller, when one is being used instead of the keys
  rateIndex = DEFAULT_RATE_PROFILE;
  // What the sticks are doing right now, for the picture of the sticks on the screen (the same axes as Sticks;
  // the throttle is -1..1 in both modes: in acro it is the lever, in angle mode the climb stick)
  shownSticks: Sticks = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };
  readonly mouse = new MouseStick(); // radio keys: the mouse is a pitch / roll stick
  // Arming: the motors only run when armed. Drones start armed unless the simulation asks for the arming step.
  armed = true;
  requireArming = false; // a new drone (and a reset) starts disarmed
  private holdLatched = false; // position hold: the place to hold is saved
  private holdBraking = 0; // s since the sticks were let go
  private holdTarget = new Vector3(); // (x, z) of the place to hold, y is not used
  private holdIntegral = new Vector3(); // m/s², (x, z) the wind push that the speed loop has learned
  private bankHold = 0; // s left of the bank assist
  private climbIntegral = 0; // m/s², game keys: what the climb speed controller adds to hold the wanted speed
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
    this.setMode(vehicle, this.ratesMode ? 'angle' : 'acro');
  }

  // [M] with the radio keys: the next one of acro, angle, horizon, position hold
  nextMode(vehicle: Vehicle) {
    this.setMode(vehicle, FLIGHT_MODES[(FLIGHT_MODES.indexOf(this.mode) + 1) % FLIGHT_MODES.length] as FlightMode);
  }

  // acro and horizon: the sticks ask for turning speeds and the throttle is the lever. angle and position hold: the
  // sticks ask for a tilt and the drone levels itself.
  get ratesMode(): boolean {
    return this.mode === 'acro' || this.mode === 'horizon';
  }

  // Text for the screen about the position hold
  get holdText(): string | undefined {
    if (this.mode !== 'poshold') return undefined;
    return this.holdLatched ? 'holding the place' : 'braking / moving';
  }

  // [1] acro, [2] angle, [3] horizon, [4] position hold
  setMode(vehicle: Vehicle, mode: FlightMode) {
    if (mode === this.mode) return;
    this.holdLatched = false;
    this.holdBraking = 0;
    this.holdIntegral.set(0, 0, 0);
    const willUseRates = mode === 'acro' || mode === 'horizon';
    if (willUseRates === this.ratesMode) {
      this.mode = mode; // the same family: the sticks and the lever stay as they are
      return;
    }
    this.attitude.reset();
    this.bankHold = 0;
    this.mouse.reset();
    if (willUseRates) {
      this.mode = mode;
      if (vehicle.state.position.y > AIRBORNE_HEIGHT) this.acro.startHover();
      else this.acro.reset();
    } else {
      this.mode = mode;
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
    this.look.sync(!this.ratesMode ? this.pilot.heading : (heading ?? 0));
  }

  // Returns the target speed (rad/s) of the motors M1..M4.
  update(
    vehicle: Vehicle,
    pressedKeys: ReadonlySet<string>,
    dt: number,
  ): number[] {
    this.precision = this.scheme === 'radio' ? RADIO_PRECISION_KEYS.some((key) => pressedKeys.has(key)) : pressedKeys.has(PRECISION_KEY);
    if (!this.armed) return this.disarmedUpdate(dt);
    if (this.ratesMode) return this.updateAcro(vehicle, pressedKeys, dt);
    return this.updateAngle(vehicle, pressedKeys, dt);
  }

  // Disarmed: the motors are stopped and the sticks do nothing (the mouse is taken so that it does not pile up)
  private disarmedUpdate(dt: number): number[] {
    this.mouse.update(dt);
    this.mouse.reset();
    this.attitude.reset();
    this.climbIntegral = 0;
    this.shownSticks = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };
    return [0, 0, 0, 0];
  }

  // [T]: the way the keys move the sticks, 'current' (our own) or 'reference' (measured from the reference game video)
  get keyFeel(): KeyFeel {
    return this.acro.feel;
  }

  toggleKeyFeel() {
    this.acro.feel = this.acro.feel.name === 'current' ? FEEL_REFERENCE : FEEL_CURRENT;
  }

  // [Space] with the radio keys: arm or disarm. Arming in the air starts from where the drone is looking.
  toggleArmed(vehicle: Vehicle) {
    this.armed = !this.armed;
    this.attitude.reset();
    this.mouse.reset();
    this.climbIntegral = 0;
    if (!this.armed) return;
    const flying = vehicle.state.position.y > AIRBORNE_HEIGHT;
    this.holdLatched = false;
    this.holdIntegral.set(0, 0, 0);
    if (!this.ratesMode) {
      this.pilot.reset();
      const heading = headingOf(vehicle.state.orientation);
      if (heading !== undefined) this.pilot.heading = heading;
    } else if (flying) this.acro.startHover();
    else this.acro.reset();
  }

  // The keys of one scheme or another. The mouse of the radio keys is not the mouse look: that one is turned off.
  setScheme(scheme: KeyScheme) {
    this.scheme = scheme;
    this.mouse.reset();
    if (scheme === 'radio') this.look = undefined;
  }

  private updateAngle(vehicle: Vehicle, pressedKeys: ReadonlySet<string>, dt: number): number[] {
    const factor = this.precision ? PRECISION_SCALE : 1;
    if (this.analog) this.pilot.setDirect(scaleSticks(this.analog, factor), dt);
    else if (this.look) this.pilot.update(scaleSticks(this.lookSticks(pressedKeys, dt), factor), dt);
    else this.pilot.update(scaleSticks(this.angleKeys(pressedKeys, dt), factor), dt);

    const { orientation, omega } = vehicle.state;
    const tiltCos = bodyToWorld(orientation, BODY_UP).y;
    // A centered stick holds the altitude, so the thrust the ground effect adds is taken
    // away again (in acro the lever is the exact thrust and the ground effect is felt)
    const gains = rotorGroundGains(this.params, vehicle.state.position, orientation, vehicle.state.velocity);
    const groundGain = gains.reduce((sum, gain) => sum + gain, 0) / gains.length;
    this.pilot.maxTilt = this.look ? LOOK_MAX_TILT : MAX_TILT;
    const minTiltCos = this.look ? LOOK_MIN_TILT_COS : undefined;
    let thrust: number;
    if (this.scheme !== 'classic' && !this.analog) {
      const stick = this.pilot.sticks.throttle;
      const height = Math.max(vehicle.state.position.y, 0);
      const sinkSpeed = Math.min(DESCENT_SPEED, 0.4 + (height / FLARE_HEIGHT) * (DESCENT_SPEED - 0.4)); // a soft landing
      const wanted = stick > 0 ? stick * CLIMB_SPEED : stick * sinkSpeed;
      const error = wanted - vehicle.state.velocity.y;
      if (Math.abs(stick) < 0.02) this.climbIntegral *= Math.exp(-dt / CLIMB_INTEGRAL_LEAK);
      else this.climbIntegral = Math.min(Math.max(this.climbIntegral + CLIMB_INTEGRAL_GAIN * error * dt, -MAX_CLIMB_INTEGRAL), MAX_CLIMB_INTEGRAL);
      const accel = Math.min(Math.max(CLIMB_GAIN * error + this.climbIntegral, -MAX_SINK_ACCEL), MAX_CLIMB_ACCEL);
      thrust = (this.params.mass * (GRAVITY + accel)) / Math.max(tiltCos, minTiltCos ?? MIN_TILT_COS) / groundGain;
    } else {
      thrust = collectiveThrust(this.params, this.pilot.sticks.throttle, tiltCos, minTiltCos) / groundGain;
    }

    // A propeller pushes less when the air flows through it (flying fast along the thrust): ask for the thrust that is
    // missing. One motor pushes k·w²·(1 − axial / (pitch·w / 2π)) = k·(w² − c·w), with c = axial·2π / pitch, so the
    // motor speed that gives the wanted thrust T is w = (c + sqrt(c² + 4T/k)) / 2.
    if (this.params.propellerPitch && thrust > 0) {
      const axial = vehicle.state.velocity.dot(bodyToWorld(orientation, BODY_UP));
      const c = Math.max((axial * 2 * Math.PI) / this.params.propellerPitch, -1e4); // (rad/s)
      const motorSpeed = (c + Math.sqrt(c * c + (thrust / this.params.thrustCoeff))) / 2; // 4T/4 per motor: T/(4k)·4
      thrust = 4 * this.params.thrustCoeff * motorSpeed * motorSpeed;
    }
    if (this.scheme === 'radio' && pressedKeys.has('KeyX')) thrust = 0; // [X]: throttle to zero (hold)
    let rollAngle = this.pilot.rollAngle;
    let pitchAngle = this.pilot.pitchAngle;
    if (this.look && !this.analog) {
      // With the mouse look the tilt gets smaller near the top speed: the thrust that holds the height gets scarce
      // (it falls with the speed and the weight is carried by the tilted motors)
      const top = pressedKeys.has('ShiftLeft') || pressedKeys.has('ShiftRight') ? LOOK_TOP_SPEED_BOOST : LOOK_TOP_SPEED;
      const speed = Math.hypot(vehicle.state.velocity.x, vehicle.state.velocity.z);
      const room = Math.min(Math.max((top - speed) / (LOOK_SPEED_SOFTNESS * top), 0), 1);
      rollAngle *= room;
      pitchAngle *= room;
    }
    this.shownSticks = { ...this.pilot.sticks };
    // (with the mouse look and no button the drone stops and stays where it is: the air drag alone would let it coast for a long time)
    if ((this.mode === 'poshold' || this.look) && !this.analog) {
      const hold = this.positionHold(vehicle, dt);
      if (hold) {
        rollAngle = hold.roll;
        pitchAngle = hold.pitch;
        this.shownSticks.roll = rollAngle / this.pilot.maxTilt; // the stick that would make this tilt
        this.shownSticks.pitch = pitchAngle / this.pilot.maxTilt;
      }
    }
    const target = targetOrientation(rollAngle, pitchAngle, this.pilot.heading);
    const torque = this.attitude.update(orientation, omega, target, dt);
    return this.equalize(mix(this.params, { thrust, torque }), vehicle);
  }

  // Position hold with the pitch and roll sticks centered: the tilt (rad) that brakes the drone and then holds its place.
  // Returns undefined while the pilot is flying it (the sticks go as they are).
  private positionHold(vehicle: Vehicle, dt: number): { roll: number; pitch: number } | undefined {
    const sticks = this.pilot.sticks;
    if (Math.abs(sticks.roll) > HOLD_STICK_LIMIT || Math.abs(sticks.pitch) > HOLD_STICK_LIMIT) {
      this.holdLatched = false;
      this.holdBraking = 0;
      this.holdIntegral.set(0, 0, 0);
      return undefined;
    }
    const { position, velocity } = vehicle.state;
    this.holdBraking += dt;
    if (!this.holdLatched && (Math.hypot(velocity.x, velocity.z) < HOLD_LATCH_SPEED || this.holdBraking > HOLD_LATCH_TIME)) {
      this.holdLatched = true;
      this.holdTarget.set(position.x, 0, position.z);
    }
    let wantX = 0;
    let wantZ = 0;
    if (this.holdLatched) {
      wantX = HOLD_POSITION_GAIN * (this.holdTarget.x - position.x);
      wantZ = HOLD_POSITION_GAIN * (this.holdTarget.z - position.z);
      const length = Math.hypot(wantX, wantZ);
      if (length > HOLD_MAX_SPEED) {
        wantX *= HOLD_MAX_SPEED / length;
        wantZ *= HOLD_MAX_SPEED / length;
      }
    }
    const errorX = wantX - velocity.x;
    const errorZ = wantZ - velocity.z;
    if (this.holdLatched) {
      this.holdIntegral.x = Math.min(Math.max(this.holdIntegral.x + HOLD_INTEGRAL_GAIN * errorX * dt, -HOLD_MAX_INTEGRAL), HOLD_MAX_INTEGRAL);
      this.holdIntegral.z = Math.min(Math.max(this.holdIntegral.z + HOLD_INTEGRAL_GAIN * errorZ * dt, -HOLD_MAX_INTEGRAL), HOLD_MAX_INTEGRAL);
    }
    let accelX = HOLD_SPEED_GAIN * errorX + this.holdIntegral.x;
    let accelZ = HOLD_SPEED_GAIN * errorZ + this.holdIntegral.z;
    const accel = Math.hypot(accelX, accelZ);
    if (accel > HOLD_MAX_ACCEL) {
      accelX *= HOLD_MAX_ACCEL / accel;
      accelZ *= HOLD_MAX_ACCEL / accel;
    }
    // to the axes of the drone: forward is (cos h, -sin h) and right is (sin h, cos h), h = the heading (+ = left)
    const h = this.pilot.heading;
    const forward = accelX * Math.cos(h) - accelZ * Math.sin(h);
    const right = accelX * Math.sin(h) + accelZ * Math.cos(h);
    return { roll: Math.atan2(right, GRAVITY), pitch: -Math.atan2(forward, GRAVITY) };
  }

  private angleKeys(pressedKeys: ReadonlySet<string>, dt = 0): Sticks {
    if (this.scheme === 'game') return sticksFromGameKeys(pressedKeys);
    const keys = sticksFromKeys(pressedKeys);
    if (this.scheme !== 'radio') return keys;
    // radio: the arrows and the mouse both push the pitch and roll sticks
    const mouse = this.mouse.update(dt);
    const clamp = (value: number) => Math.min(Math.max(value, -1), 1);
    return { ...keys, roll: clamp(keys.roll + mouse.roll), pitch: clamp(keys.pitch + mouse.pitch) };
  }

  // The keys and the mouse together: W/S climb and the arrows still work; the yaw is the mouse's
  // (A/D turn the aim instead of the drone)
  private lookSticks(pressedKeys: ReadonlySet<string>, dt: number): Sticks {
    const look = this.look as LookControl;
    look.discardPending();
    look.turnByKeys(pressedKeys, dt, this.scheme === 'game');
    const keys = this.angleKeys(pressedKeys, dt);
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
    if (this.analog) {
      // the precision key makes the sticks half way, but a radio throttle is thrust, not a stick to make smaller
      const direct = this.analog.directThrottle === true;
      const scaled = scaleSticks(this.analog, this.precision ? PRECISION_SCALE : 1);
      this.acro.updateAnalog({ ...scaled, directThrottle: direct, throttle: direct ? this.analog.throttle : scaled.throttle });
    }
    else if (this.scheme === 'radio') this.acro.updateSpring(pressedKeys, dt, this.precision, vehicle.state.position.y > AIRBORNE_HEIGHT);
    else this.acro.update(pressedKeys, dt, this.precision);
    // radio keys: the mouse pushes the pitch and roll sticks, like the arrows
    const mouseNow = this.scheme === 'radio' ? this.mouse.update(dt) : { roll: 0, pitch: 0 };
    const mouseFactor = this.precision ? PRECISION_SCALE : 1; // [Shift] makes the mouse half as strong
    const radioMouse = { roll: mouseNow.roll * mouseFactor, pitch: mouseNow.pitch * mouseFactor };
    const rates = this.rates;
    // The sticks give rates around the BODY axes: roll = x, yaw = y, pitch = z
    const wanted = new Vector3(
      stickToRate(rates.roll, limitStick(this.acro.roll + radioMouse.roll)),
      stickToRate(rates.yaw, this.acro.yaw),
      stickToRate(rates.pitch, limitStick(this.acro.pitch + radioMouse.pitch)),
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
    if (this.mode === 'horizon') {
      // The tilt of the drone seen from the world up vector, in the body axes: it gives the roll (x) and pitch (z)
      // turning speeds that level the drone, the more the sticks are centered the stronger
      const worldUp = new Vector3(0, 1, 0).applyQuaternion(vehicle.state.orientation.clone().invert());
      const stickRoll = Math.abs(limitStick(this.acro.roll + radioMouse.roll));
      const stickPitch = Math.abs(limitStick(this.acro.pitch + radioMouse.pitch));
      const fade = Math.max(1 - Math.max(stickRoll, stickPitch), 0);
      const sine = Math.hypot(worldUp.x, worldUp.z);
      const spread = Math.acos(Math.min(Math.max(worldUp.y, -1), 1)) / Math.max(sine, 0.25); // a big tilt needs a big push
      const cap = (value: number) => Math.min(Math.max(value, -HORIZON_MAX_LEVEL_RATE), HORIZON_MAX_LEVEL_RATE);
      wanted.x += fade * cap(HORIZON_LEVEL_GAIN * spread * worldUp.z);
      wanted.z += fade * cap(-HORIZON_LEVEL_GAIN * spread * worldUp.x);
    }
    const torque = this.attitude.updateRate(vehicle.state.omega, wanted, dt);
    // The left button is full throttle, like [Shift]
    const radio = this.scheme === 'radio';
    let level = this.look?.go ? 1 : this.acro.effectiveLevel(pressedKeys, !radio);
    if (radio && pressedKeys.has('KeyX')) level = 0; // [X]: throttle to zero (hold)
    const limit = (value: number) => Math.min(Math.max(value, -1), 1);
    this.shownSticks = {
      throttle: 2 * level - 1,
      roll: limit(this.acro.roll + mouseRoll + radioMouse.roll),
      pitch: limit(this.acro.pitch + mousePitch + radioMouse.pitch),
      yaw: limit(this.acro.yaw + mouseYaw),
    };
    const thrust = this.acro.direct
      ? directThrust(this.params, this.maxMotorSpeed, level, this.acro.feel.topThrustRatio)
      : acroThrust(this.params, this.maxMotorSpeed, level, this.acro.feel.topThrustRatio);
    return this.equalize(this.mixAcro(thrust, torque), vehicle);
  }

  // Motors that push the same when the air goes through the propellers (see equalizeInflow)
  private equalize(speeds: number[], vehicle: Vehicle): number[] {
    if (!this.params.propellerPitch) return speeds;
    const axial = vehicle.state.velocity.dot(bodyToWorld(vehicle.state.orientation, BODY_UP));
    return equalizeInflow(speeds, axial, this.params.propellerPitch);
  }

  private mixAcro(thrust: number, torque: Vector3): number[] {
    const maxThrustPerMotor = this.params.thrustCoeff * this.maxMotorSpeed ** 2;
    return mixAirmode(this.params, { thrust, torque }, maxThrustPerMotor);
  }

  reset() {
    this.pilot.reset();
    this.look?.sync(0); // the new drone looks along +x, and so does the mouse
    this.bankHold = 0;
    this.climbIntegral = 0;
    this.acro.reset();
    this.attitude.reset();
    this.mouse.reset();
    this.holdLatched = false;
    this.holdIntegral.set(0, 0, 0);
    this.armed = !this.requireArming;
  }
}

const limitStick = (value: number) => Math.min(Math.max(value, -1), 1);
