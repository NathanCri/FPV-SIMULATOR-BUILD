import type { Sticks } from './pilot';

// MOUSE LOOK: the mouse points a camera and the drone goes where it points.
//
// The FPV camera is on a gimbal (it is not fixed to the frame): it looks exactly where the mouse
// points. The drone turns its nose toward that direction (the yaw follows the aim) and, while a
// mouse button is held, it flies toward it: forward, and up or down as much as you look up or down.
// The drone itself stays level: it is the angle mode with sticks that the mouse makes.
// (A quad cannot tilt its nose up or down to look without accelerating, that is why the camera
// has the gimbal.)

export const LOOK_SENSITIVITY = 0.0022; // rad per pixel of mouse (about 0.126° per pixel)
export const MAX_LOOK_PITCH = (85 * Math.PI) / 180;
// The turn of the drone: the yaw stick is the angle between the nose and the aim times this, up to a
// full stick. With 2.5 the drone turns at full speed when the aim is 0.4 rad (23°) away.
const YAW_GAIN = 2.5;
// Going somewhere takes a big tilt (a quad needs about 60° to fly at 40 km/h in this air). The sticks of the
// mouse look are worth more tilt than the normal ones, and the thrust may go higher to hold the height.
export const LOOK_MAX_TILT = (72 * Math.PI) / 180; // rad, a full stick
export const LOOK_MIN_TILT_COS = 0.3; // the thrust may be up to 3.3 times the hover thrust
const GO_STICK = 0.85; // forward stick of the left button (61°)
const BOOST_STICK = 1; // ... and with [Shift] held (72°)
const BACK_STICK = 0.5;
// In acro the mouse turns the drone: the angle that is still to be turned is asked for in about this time
const ACRO_FOLLOW_TIME = 0.08; // s
const MAX_PENDING = Math.PI; // rad, never more waiting to be turned than this
const CLIMB_ANGLE = (35 * Math.PI) / 180; // looking this far up or down gives a full climb or descent
const KEY_TURN_RATE = 1.6; // rad/s, [A] and [D] turn the aim

export interface LookAim {
  yaw: number; // rad, the same as the heading: 0 = +x, positive = to the left (seen from above)
  pitch: number; // rad, positive = looking up
}

export function wrapAngle(angle: number): number {
  const turn = Math.PI * 2;
  return angle - turn * Math.round(angle / turn);
}

export class LookControl {
  aim: LookAim = { yaw: 0, pitch: 0 };
  go = false; // left button: fly toward the aim
  back = false; // right button: fly backward
  // The angle the mouse has moved that the drone has not turned yet (acro mode)
  private pendingYaw = 0;
  private pendingPitch = 0;

  // Start looking where the drone is looking
  sync(heading: number) {
    this.aim = { yaw: wrapAngle(heading), pitch: 0 };
    this.go = false;
    this.back = false;
    this.pendingYaw = 0;
    this.pendingPitch = 0;
  }

  // dx, dy: movement of the mouse in pixels (right and down are positive).
  // scale: 1 normally, less for fine aim (the precision key).
  turn(dx: number, dy: number, scale = 1) {
    const k = LOOK_SENSITIVITY * scale;
    this.pendingYaw = Math.min(Math.max(this.pendingYaw - dx * k, -MAX_PENDING), MAX_PENDING);
    this.pendingPitch = Math.min(Math.max(this.pendingPitch - dy * k, -MAX_PENDING), MAX_PENDING);
    this.aim = {
      yaw: wrapAngle(this.aim.yaw - dx * k),
      pitch: Math.min(Math.max(this.aim.pitch - dy * k, -MAX_LOOK_PITCH), MAX_LOOK_PITCH),
    };
  }

  // [A] / [D] also turn the aim, for a keyboard without a good mouse. With the game keys ([A]/[D] slide the drone
  // sideways) the arrows do it: left / right turn, up / down tilt the camera.
  turnByKeys(pressed: ReadonlySet<string>, dt: number, game = false) {
    const [left, right] = game ? ['ArrowLeft', 'ArrowRight'] : ['KeyA', 'KeyD'];
    const turn = (pressed.has(left as string) ? 1 : 0) - (pressed.has(right as string) ? 1 : 0);
    if (turn !== 0) this.aim = { ...this.aim, yaw: wrapAngle(this.aim.yaw + turn * KEY_TURN_RATE * dt) };
    const tilt = game ? (pressed.has('ArrowUp') ? 1 : 0) - (pressed.has('ArrowDown') ? 1 : 0) : 0;
    if (tilt !== 0) {
      const pitch = Math.min(Math.max(this.aim.pitch + tilt * KEY_TURN_RATE * dt, -MAX_LOOK_PITCH), MAX_LOOK_PITCH);
      this.aim = { ...this.aim, pitch };
    }
  }

  // Angle mode does not use the pending turn (the aim is what counts)
  discardPending() {
    this.pendingYaw = 0;
    this.pendingPitch = 0;
  }

  // ACRO: the mouse turns the drone itself, like the mouse of a first person game turns the head.
  // The angle the mouse moved is waiting to be turned; what the drone really turned (its angular
  // speed, around the body axes: yaw about y, + = left, and pitch about z, + = nose up) is taken off it
  // at each step. So the drone turns exactly as much as the mouse moved, even if it is slow to start.
  // Returns the turning speeds (rad/s) to ask for now, never more than maxRate.
  consumeRates(dt: number, maxRate: number, yawSpeed: number, pitchSpeed: number): { yaw: number; pitch: number } {
    this.pendingYaw = Math.min(Math.max(this.pendingYaw - yawSpeed * dt, -MAX_PENDING), MAX_PENDING);
    this.pendingPitch = Math.min(Math.max(this.pendingPitch - pitchSpeed * dt, -MAX_PENDING), MAX_PENDING);
    const rate = (pending: number) => Math.min(Math.max(pending / ACRO_FOLLOW_TIME, -maxRate), maxRate);
    return { yaw: rate(this.pendingYaw), pitch: rate(this.pendingPitch) };
  }

  // What the mouse asks of the drone: yaw toward the aim, and forward / climb while a button is held.
  // heading: where the drone's target heading is now.
  // boost: [Shift] is held (the full tilt)
  sticks(heading: number, boost = false): Sticks {
    const error = wrapAngle(this.aim.yaw - heading);
    let pitch = 0;
    let throttle = 0;
    if (this.go) {
      pitch -= boost ? BOOST_STICK : GO_STICK; // negative pitch stick = nose down = forward
      throttle = Math.min(Math.max(this.aim.pitch / CLIMB_ANGLE, -1), 1);
    }
    if (this.back) pitch += BACK_STICK;
    return {
      throttle,
      roll: 0,
      pitch,
      yaw: Math.min(Math.max(error * YAW_GAIN, -1), 1),
    };
  }
}
