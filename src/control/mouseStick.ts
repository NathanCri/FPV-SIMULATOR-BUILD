// The mouse as a stick (the radio keys): moving the mouse pushes the pitch / roll stick, like the arrow keys
// do, and the stick springs back to the center when the mouse stops.
//   mouse to the right = bank right       mouse forward (up the screen) = nose down = fly forward
//   mouse to the left  = bank left        mouse back (down the screen)  = nose up   = fly backward
// A stick that is held away from the center needs a mouse that keeps moving (the speed of the mouse is the stick:
// about 150 pixels per second is half a stick).
export const MOUSE_PIXELS_FOR_FULL_STICK = 200; // px of mouse that push a stick all the way, with a sensitivity of 1
// The sensitivity (a multiplier) starts low: at 1 a small move of the mouse already pushes the stick far. [ and ] change it.
export const DEFAULT_MOUSE_SENSITIVITY = 0.4; // (500 px for a full stick)
export const MIN_MOUSE_SENSITIVITY = 0.1;
export const MAX_MOUSE_SENSITIVITY = 3;
export const SENSITIVITY_STEP = 1.25; // each key press multiplies or divides by this
export const MOUSE_RETURN_RATE = 1.5; // 1/s, how fast the stick goes back to the center

const clamp = (value: number) => Math.min(Math.max(value, -1), 1);

export class MouseStick {
  roll = 0; // + banks to the right
  pitch = 0; // + nose up (the same as Sticks)
  sensitivity = DEFAULT_MOUSE_SENSITIVITY;
  private pendingX = 0; // px that the mouse moved since the last update
  private pendingY = 0;

  // dx, dy: movement of the mouse in pixels (right and down are positive)
  move(dx: number, dy: number) {
    this.pendingX += dx;
    this.pendingY += dy;
  }

  // Takes what the mouse moved and lets the stick go back to the center a little. Returns the two stick axes.
  update(dt: number): { roll: number; pitch: number } {
    const perPixel = this.sensitivity / MOUSE_PIXELS_FOR_FULL_STICK;
    this.roll = clamp(this.roll + this.pendingX * perPixel);
    this.pitch = clamp(this.pitch + this.pendingY * perPixel);
    this.pendingX = 0;
    this.pendingY = 0;
    const keep = Math.exp(-MOUSE_RETURN_RATE * dt);
    this.roll *= keep;
    this.pitch *= keep;
    return { roll: this.roll, pitch: this.pitch };
  }

  // [ and ]: less or more
  adjust(direction: 1 | -1) {
    const next = direction > 0 ? this.sensitivity * SENSITIVITY_STEP : this.sensitivity / SENSITIVITY_STEP;
    this.sensitivity = Math.min(Math.max(next, MIN_MOUSE_SENSITIVITY), MAX_MOUSE_SENSITIVITY);
  }

  reset() {
    this.roll = 0;
    this.pitch = 0;
    this.pendingX = 0;
    this.pendingY = 0;
  }
}
