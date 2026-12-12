import { NO_CONTROLS } from '../physics/airplane';
import type { FlightControls } from '../physics/airplane';

// Keyboard -> airplane controls.
//   [W] / [S]       more / less throttle (it stays where you leave it)
//   [Up] / [Down]   push the stick forward (nose down) / pull it back (nose up)
//   [Left] / [Right] roll left / right
//   [A] / [D]       rudder left / right
//   [X]             throttle to zero

// How far each stick goes with the key pressed. A model plane flies better
// with soft inputs from a keyboard, which only has "on" and "off".
export const STICK_SCALE = { elevator: 0.8, aileron: 0.6, rudder: 0.6 } as const;
const THROTTLE_RATE = 0.4; // 1/s: from 0 to full throttle in 2.5 s
const STICK_PRESS_RATE = 5; // 1/s: how fast a stick moves while the key is pressed
const STICK_RELEASE_RATE = 8; // 1/s: how fast it comes back to the center

// Moves `current` toward `target` by at most `rate * dt`.
export function approach(current: number, target: number, rate: number, dt: number): number {
  const step = rate * dt;
  if (target > current) return Math.min(target, current + step);
  return Math.max(target, current - step);
}

function axis(pressed: ReadonlySet<string>, negative: string[], positive: string[]): number {
  const minus = negative.some((code) => pressed.has(code));
  const plus = positive.some((code) => pressed.has(code));
  return (plus ? 1 : 0) - (minus ? 1 : 0);
}

export class AirplanePilot {
  private controls: FlightControls = { ...NO_CONTROLS };

  reset(throttle = 0) {
    this.controls = { ...NO_CONTROLS, throttle };
  }

  update(pressed: ReadonlySet<string>, dt: number): FlightControls {
    const c = this.controls;

    const throttleKeys = axis(pressed, ['KeyS'], ['KeyW']);
    c.throttle = Math.min(1, Math.max(0, c.throttle + throttleKeys * THROTTLE_RATE * dt));
    if (pressed.has('KeyX')) c.throttle = 0;

    const move = (current: number, direction: number, scale: number): number => {
      const rate = direction === 0 ? STICK_RELEASE_RATE : STICK_PRESS_RATE;
      return approach(current, direction * scale, rate, dt);
    };
    // Arrow UP pushes the stick forward = elevator negative (nose down)
    c.elevator = move(c.elevator, axis(pressed, ['ArrowUp'], ['ArrowDown']), STICK_SCALE.elevator);
    c.aileron = move(c.aileron, axis(pressed, ['ArrowLeft'], ['ArrowRight']), STICK_SCALE.aileron);
    c.rudder = move(c.rudder, axis(pressed, ['KeyA'], ['KeyD']), STICK_SCALE.rudder);

    return { ...c };
  }
}
