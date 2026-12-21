import { GRAVITY } from '../physics/constants';
import type { QuadParams } from '../physics/quadcopter';
import type { AnalogSticks } from './gamepad';
import { DOWN_KEYS, PRECISION_SCALE, scaleSticks, sticksFromKeys } from './pilot';

// A key is all or nothing, so the virtual stick moves slowly away from the center (a short tap
// is a small movement, a long press is a flip) and comes back to the center quickly (it stops the turn).
const STICK_OUT_RATE = 2.5; // 1/s
const STICK_RETURN_RATE = 6; // 1/s

// How the keys move the virtual sticks. 'current' is the style we flew until now; 'reference' is measured from the
// video of the reference FPV game (key overlay + optical flow of the picture, see CONVENTIONS): a key gives a
// rotation that starts within about 2 frames (0.13 s at 15 fps) and stops within about 0.2 s after the release,
// and a tap turns the drone by about 11-18 degrees (peak roll about 90-100 deg/s), so the arrows and A/D only
// push the stick part of the way (freestyle rates: stick 0.4 = about 110 deg/s roll, 0.3 = about 55 deg/s yaw).
export interface KeyFeel {
  readonly name: 'current' | 'reference';
  readonly outRate: number; // 1/s, how fast a key pushes the stick away from the center
  readonly returnRate: number; // 1/s, how fast it comes back
  readonly rollPitchMax: number; // the most the arrows push the roll and pitch sticks (0..1)
  readonly yawMax: number; // the most [A] / [D] push the yaw stick
  readonly topThrustRatio: number; // the most thrust the throttle can give, in times the weight (Infinity = the motors' own limit)
}
export const FEEL_CURRENT: KeyFeel = { name: 'current', outRate: STICK_OUT_RATE, returnRate: STICK_RETURN_RATE, rollPitchMax: 1, yawMax: 1, topThrustRatio: Number.POSITIVE_INFINITY };
export const FEEL_REFERENCE: KeyFeel = { name: 'reference', outRate: 3.5, returnRate: 6, rollPitchMax: 0.4, yawMax: 0.3, topThrustRatio: 1.85 };
const THROTTLE_SPEED = 0.35; // 1/s: how fast [W] / [S] move the throttle lever
const PRECISION_THROTTLE = 0.3; // times that speed while the precision key is held
const MAX_THRUST_USED = 0.85; // the top of the throttle is 85 % of the real maximum: the rest is for turning

// The sticks in acro mode. Unlike angle mode the throttle is a LEVER that stays where
// you leave it (like on a real radio): [W] pushes it up, [S] pulls it down, and
// [Shift] is full throttle while you hold it. [Space] and [Ctrl] move it too (up / down).
export class AcroPilot {
  roll = 0; // + banks to the right
  pitch = 0; // + nose up
  yaw = 0; // + turns left
  level = 0; // 0..1, the throttle lever (0.5 = the thrust that holds the weight)
  feel: KeyFeel = FEEL_CURRENT;
  direct = false; // a radio throttle: the lever IS the thrust (0 = none, 1 = the top), no hover at the middle
  throttle = 0; // -1..1, the spring throttle of the radio keys (0 = hover); level = 0.5 + 0.5 * throttle

  // precise: the precision key is held, the sticks go half way and the lever moves slowly
  update(pressed: ReadonlySet<string>, dt: number, precise = false) {
    const raw = precise ? scaleSticks(sticksFromKeys(pressed), PRECISION_SCALE) : sticksFromKeys(pressed);
    this.direct = false;
    this.moveSticks(raw.roll, raw.pitch, raw.yaw, dt);
    const leverSpeed = precise ? THROTTLE_SPEED * PRECISION_THROTTLE : THROTTLE_SPEED;
    // (the lever is moved by the key itself: the scaled stick is only for the turns)
    // ([W]/[S] as always, and also [Space] up and [Ctrl]/[Z] down, the keys of the game pattern)
    const spaceAndCtrl = (pressed.has('Space') ? 1 : 0) - (DOWN_KEYS.some((key) => pressed.has(key)) ? 1 : 0);
    const leverDirection = Math.min(Math.max(sticksFromKeys(pressed).throttle + spaceAndCtrl, -1), 1);
    this.level = Math.min(Math.max(this.level + leverDirection * leverSpeed * dt, 0), 1);
  }

  // The radio keys: the roll, pitch and yaw as always, but the throttle is a stick with a spring: [W] pushes it up,
  // [S] down and when you let go it comes back to the hover. On the ground (not airborne) a throttle that is not
  // pushed up means idle motors, so the drone stays where it is until [W] is pressed.
  updateSpring(pressed: ReadonlySet<string>, dt: number, precise: boolean, airborne: boolean) {
    this.direct = false;
    const keys = sticksFromKeys(pressed);
    const factor = precise ? PRECISION_SCALE : 1;
    this.moveSticks(keys.roll * factor, keys.pitch * factor, keys.yaw * factor, dt);
    this.throttle = moveStick(this.throttle, keys.throttle * factor, dt, this.feel.outRate, this.feel.returnRate); // the same speed as [A] / [D]
    this.level = airborne || this.throttle > 0 ? 0.5 + 0.5 * this.throttle : 0;
  }

  private moveSticks(roll: number, pitch: number, yaw: number, dt: number) {
    const f = this.feel;
    this.roll = moveStick(this.roll, roll * f.rollPitchMax, dt, f.outRate, f.returnRate);
    this.pitch = moveStick(this.pitch, pitch * f.rollPitchMax, dt, f.outRate, f.returnRate);
    this.yaw = moveStick(this.yaw, yaw * f.yawMax, dt, f.outRate, f.returnRate);
  }

  // A game controller: the sticks are used as they are. The throttle stick is the lever itself
  // (the middle is the hover), as on a radio.
  updateAnalog(sticks: AnalogSticks) {
    this.roll = sticks.roll;
    this.pitch = sticks.pitch;
    this.yaw = sticks.yaw;
    this.direct = sticks.directThrottle === true;
    this.level = 0.5 + 0.5 * sticks.throttle;
  }

  // The lever that the motors see: [Shift] pushes it to the top while it is held
  // (shiftIsFull: false with the radio keys, where [Shift] is the precision key)
  effectiveLevel(pressed: ReadonlySet<string>, shiftIsFull = true): number {
    return shiftIsFull && (pressed.has('ShiftLeft') || pressed.has('ShiftRight')) ? 1 : this.level;
  }

  // Start in the air: the lever in the hover position, so the drone does not fall
  startHover() {
    this.roll = 0;
    this.pitch = 0;
    this.yaw = 0;
    this.level = 0.5;
    this.throttle = 0;
  }

  reset() {
    this.roll = 0;
    this.pitch = 0;
    this.yaw = 0;
    this.level = 0;
    this.throttle = 0;
  }
}

function moveStick(current: number, target: number, dt: number, outRate = STICK_OUT_RATE, returnRate = STICK_RETURN_RATE): number {
  const goingOut = target !== 0 && target * current >= 0 && Math.abs(target) > Math.abs(current);
  const step = (goingOut ? outRate : returnRate) * dt;
  return current + Math.min(Math.max(target - current, -step), step);
}

// Most thrust (N) the four motors can give together
export function maxTotalThrust(params: QuadParams, maxMotorSpeed: number): number {
  return 4 * params.thrustCoeff * maxMotorSpeed ** 2;
}

// Throttle lever (0..1) -> thrust (N). The middle of the lever is the hover thrust, so
// the fine control is where you need it; the top is the strong part (a quadratic curve).
function topThrustRatioOf(params: QuadParams, maxMotorSpeed: number, topRatioLimit: number): number {
  const weight = params.mass * GRAVITY;
  return Math.min(Math.max((MAX_THRUST_USED * maxTotalThrust(params, maxMotorSpeed)) / weight, 1.2), Math.max(topRatioLimit, 1.01));
}

// A radio throttle (the lever stays where you leave it, the bottom is zero thrust): the thrust is the lever times the
// most thrust we use. The hover is wherever the weight is carried: about 1 / top ratio of the lever.
export function directThrust(params: QuadParams, maxMotorSpeed: number, level: number, topRatioLimit = Number.POSITIVE_INFINITY): number {
  const l = Math.min(Math.max(level, 0), 1);
  return l * topThrustRatioOf(params, maxMotorSpeed, topRatioLimit) * params.mass * GRAVITY;
}

export function acroThrust(params: QuadParams, maxMotorSpeed: number, level: number, topRatioLimit = Number.POSITIVE_INFINITY): number {
  const weight = params.mass * GRAVITY;
  const topRatio = topThrustRatioOf(params, maxMotorSpeed, topRatioLimit);
  const l = Math.min(Math.max(level, 0), 1);
  const ratio = l <= 0.5 ? 2 * l : 1 + (topRatio - 1) * (2 * l - 1) ** 2;
  return ratio * weight;
}
