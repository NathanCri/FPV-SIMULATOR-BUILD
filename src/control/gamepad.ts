// A game controller works like the radio of a real FPV pilot: two analog sticks. Mode 2, the
// most common one: the left stick is throttle (up/down) and yaw (left/right), the right stick
// is pitch (up/down) and roll (left/right).
export interface AnalogSticks {
  throttle: number; // -1..1, + = up
  roll: number; // + = bank to the right
  pitch: number; // + = nose up
  yaw: number; // + = turn left
  directThrottle?: boolean; // a radio throttle: it stays put and the bottom is zero thrust (no hover at the middle)
}

export const DEADZONE = 0.1;

// A small movement around the center does nothing, then the stick grows from zero (no jump)
export function deadzone(value: number, zone = DEADZONE): number {
  const magnitude = Math.abs(value);
  if (magnitude <= zone) return 0;
  return Math.sign(value) * Math.min((magnitude - zone) / (1 - zone), 1);
}

// The "standard" layout of the browser: axes 0 and 1 = left stick (x, y), 2 and 3 = right stick.
// On the axes of a stick, up is negative.
export function sticksFromAxes(axes: readonly number[]): AnalogSticks {
  const axis = (index: number) => deadzone(axes[index] ?? 0);
  return {
    throttle: -axis(1),
    yaw: -axis(0), // stick to the left = turn left
    pitch: axis(3), // stick down = nose up (pull back)
    roll: axis(2),
  };
}

// Buttons (standard layout) -> the keys that already exist
export const BUTTON_KEYS: Readonly<Record<number, string>> = {
  0: 'KeyM', // A: angle / acro
  3: 'KeyG', // Y: the rates
  8: 'KeyC', // back/select: the camera
  9: 'KeyR', // start: reset
};

export function isMoving(sticks: AnalogSticks, limit = 0.2): boolean {
  return (
    Math.abs(sticks.roll) > limit ||
    Math.abs(sticks.pitch) > limit ||
    Math.abs(sticks.yaw) > limit ||
    Math.abs(sticks.throttle) > limit
  );
}
