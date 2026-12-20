import { GRAVITY } from '../physics/constants';
import type { QuadParams } from '../physics/quadcopter';
import type { AnalogSticks } from './gamepad';
import { PRECISION_SCALE, scaleSticks, sticksFromKeys } from './pilot';

// A key is all or nothing, so the virtual stick moves slowly away from the center (a short tap
// is a small movement, a long press is a flip) and comes back to the center quickly (it stops the turn).
const STICK_OUT_RATE = 2.5; // 1/s
const STICK_RETURN_RATE = 6; // 1/s
const THROTTLE_SPEED = 0.35; // 1/s: how fast [W] / [S] move the throttle lever
const PRECISION_THROTTLE = 0.3; // times that speed while the precision key is held
const MAX_THRUST_USED = 0.85; // the top of the throttle is 85 % of the real maximum: the rest is for turning

// The sticks in acro mode. Unlike angle mode the throttle is a LEVER that stays where
// you leave it (like on a real radio): [W] pushes it up, [S] pulls it down, and
// [Shift] is full throttle while you hold it.
export class AcroPilot {
  roll = 0; // + banks to the right
  pitch = 0; // + nose up
  yaw = 0; // + turns left
  level = 0; // 0..1, the throttle lever (0.5 = the thrust that holds the weight)

  // precise: the precision key is held, the sticks go half way and the lever moves slowly
  update(pressed: ReadonlySet<string>, dt: number, precise = false) {
    const raw = precise ? scaleSticks(sticksFromKeys(pressed), PRECISION_SCALE) : sticksFromKeys(pressed);
    this.roll = moveStick(this.roll, raw.roll, dt);
    this.pitch = moveStick(this.pitch, raw.pitch, dt);
    this.yaw = moveStick(this.yaw, raw.yaw, dt);
    const leverSpeed = precise ? THROTTLE_SPEED * PRECISION_THROTTLE : THROTTLE_SPEED;
    // (the lever is moved by the key itself: the scaled stick is only for the turns)
    const leverDirection = sticksFromKeys(pressed).throttle;
    this.level = Math.min(Math.max(this.level + leverDirection * leverSpeed * dt, 0), 1);
  }

  // A game controller: the sticks are used as they are. The throttle stick is the lever itself
  // (the middle is the hover), as on a radio.
  updateAnalog(sticks: AnalogSticks) {
    this.roll = sticks.roll;
    this.pitch = sticks.pitch;
    this.yaw = sticks.yaw;
    this.level = 0.5 + 0.5 * sticks.throttle;
  }

  // The lever that the motors see: [Shift] pushes it to the top while it is held
  effectiveLevel(pressed: ReadonlySet<string>): number {
    return pressed.has('ShiftLeft') || pressed.has('ShiftRight') ? 1 : this.level;
  }

  // Start in the air: the lever in the hover position, so the drone does not fall
  startHover() {
    this.roll = 0;
    this.pitch = 0;
    this.yaw = 0;
    this.level = 0.5;
  }

  reset() {
    this.roll = 0;
    this.pitch = 0;
    this.yaw = 0;
    this.level = 0;
  }
}

function moveStick(current: number, target: number, dt: number): number {
  const goingOut = target !== 0 && target * current >= 0 && Math.abs(target) > Math.abs(current);
  const step = (goingOut ? STICK_OUT_RATE : STICK_RETURN_RATE) * dt;
  return current + Math.min(Math.max(target - current, -step), step);
}

// Most thrust (N) the four motors can give together
export function maxTotalThrust(params: QuadParams, maxMotorSpeed: number): number {
  return 4 * params.thrustCoeff * maxMotorSpeed ** 2;
}

// Throttle lever (0..1) -> thrust (N). The middle of the lever is the hover thrust, so
// the fine control is where you need it; the top is the strong part (a quadratic curve).
export function acroThrust(params: QuadParams, maxMotorSpeed: number, level: number): number {
  const weight = params.mass * GRAVITY;
  const topRatio = Math.max(
    (MAX_THRUST_USED * maxTotalThrust(params, maxMotorSpeed)) / weight,
    1.2,
  );
  const l = Math.min(Math.max(level, 0), 1);
  const ratio = l <= 0.5 ? 2 * l : 1 + (topRatio - 1) * (2 * l - 1) ** 2;
  return ratio * weight;
}
