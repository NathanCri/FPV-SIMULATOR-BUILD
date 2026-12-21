import { GRAVITY } from '../physics/constants';
import type { QuadParams } from '../physics/quadcopter';

export const MAX_TILT = (30 * Math.PI) / 180; // rad, full stick in angle mode
export const MAX_YAW_RATE = 2; // rad/s (about 115 °/s), full yaw stick
const STICK_RATE = 4; // 1/s: how fast a key moves the virtual stick
const THROTTLE_RANGE = 0.5; // full throttle stick = 50 % more thrust than hover
export const MIN_TILT_COS = 0.5; // tilt compensation never asks for more than 2x thrust

// Virtual sticks, each one between -1 and 1.
export interface Sticks {
  throttle: number; // + climb, - descend (0 = hold altitude)
  roll: number; // + bank to the right
  pitch: number; // + nose up
  yaw: number; // + turn left (counter-clockwise seen from above, around +y)
}

// Precision mode: while this key is held the sticks only go half way, for small, careful moves
// (in angle mode that is a 15° tilt, in acro the stick is half way, a lot less than half the rate).
export const PRECISION_KEY = 'KeyX';
export const PRECISION_SCALE = 0.5;
// With the radio keys [X] cuts the throttle, so the precision key is [Shift] (hold)
export const RADIO_PRECISION_KEYS = ['ShiftLeft', 'ShiftRight'] as const;

export function scaleSticks(sticks: Sticks, factor: number): Sticks {
  return {
    throttle: sticks.throttle * factor,
    roll: sticks.roll * factor,
    pitch: sticks.pitch * factor,
    yaw: sticks.yaw * factor,
  };
}

// Keys (KeyboardEvent.code):
//   W / S = climb / descend       A / D = turn left / right
//   Arrow keys: Up = fly forward (nose down), Down = backward, Left / Right = bank
export function sticksFromKeys(pressed: ReadonlySet<string>): Sticks {
  const axis = (plus: string, minus: string) =>
    (pressed.has(plus) ? 1 : 0) - (pressed.has(minus) ? 1 : 0);
  return {
    throttle: axis('KeyW', 'KeyS'),
    roll: axis('ArrowRight', 'ArrowLeft'),
    pitch: axis('ArrowDown', 'ArrowUp'),
    yaw: axis('KeyA', 'KeyD'),
  };
}

// The keys of a first person game (the pattern of the reference videos): [W] forward, [S] backward, [A] left, [D] right
// (they slide sideways, they do not turn), [Space] up, [Ctrl] down ([Z] too: [Ctrl]+[W] closes the tab in some browsers).
// The arrows turn the drone / the camera (see FlightController), so there is no yaw on these keys.
export const DOWN_KEYS = ['ControlLeft', 'ControlRight', 'KeyZ'] as const;
export function sticksFromGameKeys(pressed: ReadonlySet<string>): Sticks {
  const axis = (plus: boolean, minus: boolean) => (plus ? 1 : 0) - (minus ? 1 : 0);
  return {
    throttle: axis(pressed.has('Space'), DOWN_KEYS.some((key) => pressed.has(key))),
    roll: axis(pressed.has('KeyD'), pressed.has('KeyA')),
    pitch: axis(pressed.has('KeyS'), pressed.has('KeyW')), // + nose up, so forward is the minus
    yaw: axis(pressed.has('ArrowLeft'), pressed.has('ArrowRight')), // + turns left
  };
}

function moveToward(current: number, target: number, maxStep: number): number {
  const difference = target - current;
  return current + Math.min(Math.max(difference, -maxStep), maxStep);
}

// Smooths the keys into stick movements and integrates the yaw command into a
// target heading.
export class Pilot {
  sticks: Sticks = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };
  maxTilt = MAX_TILT; // rad, the tilt of a full stick (mouse look uses much more: it is for going fast)
  heading = 0; // rad, around the world +y axis

  update(raw: Sticks, dt: number) {
    const step = STICK_RATE * dt;
    this.sticks = {
      throttle: moveToward(this.sticks.throttle, raw.throttle, step),
      roll: moveToward(this.sticks.roll, raw.roll, step),
      pitch: moveToward(this.sticks.pitch, raw.pitch, step),
      yaw: moveToward(this.sticks.yaw, raw.yaw, step),
    };
    this.heading += this.sticks.yaw * MAX_YAW_RATE * dt;
  }

  // Analog sticks (a game controller) already move smoothly: use them as they are
  setDirect(raw: Sticks, dt: number) {
    this.sticks = { ...raw };
    this.heading += this.sticks.yaw * MAX_YAW_RATE * dt;
  }

  get rollAngle(): number {
    return this.sticks.roll * this.maxTilt;
  }

  get pitchAngle(): number {
    return this.sticks.pitch * this.maxTilt;
  }

  reset() {
    this.sticks = { throttle: 0, roll: 0, pitch: 0, yaw: 0 };
    this.heading = 0;
  }
}

// Total thrust (N) for the throttle stick. A centered stick holds the altitude
// (thrust = weight). The thrust is divided by cos(tilt) so that banking does not
// make the quad lose height (altitude assist).
export function collectiveThrust(
  params: QuadParams,
  throttleStick: number,
  tiltCos: number,
  minTiltCos = MIN_TILT_COS, // the thrust is never more than 1 / this times the hover thrust
): number {
  const weight = params.mass * GRAVITY;
  const wanted = weight * (1 + THROTTLE_RANGE * throttleStick);
  return wanted / Math.max(tiltCos, minTiltCos);
}
