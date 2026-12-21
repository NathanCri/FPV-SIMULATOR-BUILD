import type { AnalogSticks } from './gamepad';
import { deadzone } from './gamepad';

// A radio or a game controller as the browser shows it: a list of axes (-1..1) and buttons. Radios send their
// channels in any order (AETR, TAER...), with a different range and direction, so nothing is assumed: where each
// stick is, which way it goes and how far it moves are in a ControllerConfig that the setup screen ([Y]) makes.

export interface AxisBinding {
  index: number; // position in the list of axes of the browser
  invert: boolean; // the axis goes the opposite way
  min: number; // value at one end of the stick
  max: number; // value at the other end
}

export interface ArmBinding {
  button: number;
  // 'button': every press arms or disarms. 'switch': it stays pressed while on (on = armed, off = disarmed).
  kind: 'button' | 'switch';
}

export interface ControllerConfig {
  throttle: AxisBinding;
  yaw: AxisBinding;
  pitch: AxisBinding;
  roll: AxisBinding;
  // true: a radio throttle (it stays where you leave it; the bottom is zero thrust, there is no hover at the middle).
  // false: a game controller (a spring brings it to the middle, which is the hover)
  throttleStaysPut: boolean;
  arm: ArmBinding | null;
}

const axis = (index: number, invert: boolean): AxisBinding => ({ index, invert, min: -1, max: 1 });

// The standard layout of the browser (a game controller): axes 0, 1 = left stick, 2, 3 = right stick; up is negative.
// [RB] (button 5) arms.
export const DEFAULT_CONTROLLER: ControllerConfig = {
  throttle: axis(1, true),
  yaw: axis(0, true), // stick to the left = turn left
  pitch: axis(3, false), // stick down = nose up
  roll: axis(2, false),
  throttleStaysPut: false,
  arm: { button: 5, kind: 'button' },
};

// A raw axis value -> -1..1 for its stick, using the calibrated ends: the middle of the two ends is 0
export function normalizeAxis(raw: number, binding: AxisBinding): number {
  const low = Math.min(binding.min, binding.max);
  const high = Math.max(binding.min, binding.max);
  const span = high - low;
  if (span < 0.2) return 0; // an axis that does not move (a broken calibration)
  const unit = Math.min(Math.max(((raw - low) / span) * 2 - 1, -1), 1);
  return binding.invert ? -unit : unit;
}

export function sticksFromPad(axes: readonly number[], config: ControllerConfig): AnalogSticks {
  const read = (binding: AxisBinding) => normalizeAxis(axes[binding.index] ?? 0, binding);
  return {
    // a throttle that stays put is used as it is (no dead zone in the middle: the middle is not special)
    throttle: config.throttleStaysPut ? read(config.throttle) : deadzone(read(config.throttle)),
    yaw: deadzone(read(config.yaw)),
    pitch: deadzone(read(config.pitch)),
    roll: deadzone(read(config.roll)),
    directThrottle: config.throttleStaysPut,
  };
}

const STORAGE_KEY = 'fpv-controller-config';

function validBinding(value: unknown): value is AxisBinding {
  const b = value as AxisBinding;
  return (
    typeof b === 'object' &&
    b !== null &&
    Number.isInteger(b.index) &&
    b.index >= 0 &&
    typeof b.invert === 'boolean' &&
    Number.isFinite(b.min) &&
    Number.isFinite(b.max)
  );
}

// Only a complete and sane configuration is accepted; anything else gives the default one
export function parseControllerConfig(text: string | null): ControllerConfig {
  if (!text) return DEFAULT_CONTROLLER;
  try {
    const data = JSON.parse(text) as ControllerConfig;
    const axesOk = [data.throttle, data.yaw, data.pitch, data.roll].every(validBinding);
    const armOk =
      data.arm === null ||
      (typeof data.arm === 'object' && Number.isInteger(data.arm.button) && (data.arm.kind === 'button' || data.arm.kind === 'switch'));
    if (!axesOk || !armOk || typeof data.throttleStaysPut !== 'boolean') return DEFAULT_CONTROLLER;
    return data;
  } catch {
    return DEFAULT_CONTROLLER;
  }
}

export function loadControllerConfig(): ControllerConfig {
  try {
    return parseControllerConfig(localStorage.getItem(STORAGE_KEY));
  } catch {
    return DEFAULT_CONTROLLER; // no storage in this browser context
  }
}

export function saveControllerConfig(config: ControllerConfig) {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(config));
  } catch {
    // light convenience only: not being able to save is not an error
  }
}
