import { DEFAULT_CONTROLLER, type AxisBinding, type ControllerConfig } from './controllerConfig';

// The setup screen of the radio / game controller ([Y]). It finds out which axis is which, which way each one goes
// and how far it moves, so a radio with its channels in any order (AETR, TAER...) works. It is a small state machine
// that is fed what the browser reports (axes, buttons, time), so it can be tested without a controller.

export type WizardStep = 'throttle' | 'yaw' | 'pitch' | 'roll' | 'range' | 'kind' | 'arm' | 'done';

const MOVE_NEEDED = 0.6; // how far an axis must go from where it was to count as "this is the one"
const SETTLE_TIME = 0.6; // s to wait at the start of a step before the starting values are taken
const RANGE_TIME = 5; // s to move all the sticks to every end
const SWITCH_HOLD_TIME = 1.2; // s: a button still pressed after this long is a switch that is on

const DESIRED_SIGN = { throttle: 1, yaw: -1, pitch: -1, roll: 1 } as const;

interface Found {
  index: number;
  invert: boolean;
}

export class ControllerWizard {
  step: WizardStep = 'throttle';
  private readonly found: Partial<Record<'throttle' | 'yaw' | 'pitch' | 'roll', Found>> = {};
  private stepStart = 0;
  private started = false;
  private baseline: number[] = [];
  private mins: number[] = [];
  private maxs: number[] = [];
  private throttleStaysPut = false;
  private armButton: number | undefined;
  private armPressedAt = 0;
  private armKind: 'button' | 'switch' = 'button';
  private result: ControllerConfig | undefined;

  get config(): ControllerConfig | undefined {
    return this.result;
  }

  // What to show on the screen
  get message(): string {
    switch (this.step) {
      case 'throttle':
        return 'Push the THROTTLE stick all the way UP (leave it there)';
      case 'yaw':
        return 'Push the YAW stick to the RIGHT (the stick that turns the nose)';
      case 'pitch':
        return 'Push the PITCH stick FORWARD (up, the way you fly forward)';
      case 'roll':
        return 'Push the ROLL stick to the RIGHT';
      case 'range':
        return 'Now move ALL the sticks to every end, a few times';
      case 'kind':
        return 'Does the THROTTLE stick stay where you leave it, with zero at the bottom (a radio)?  [Y] yes  [N] no (game controller)';
      case 'arm':
        return 'Press your ARM button, or flip your ARM switch to ON   ([S] skips: [Space] arms)';
      case 'done':
        return 'Controller ready. [Y] closes this screen. Remember: motors stop with the throttle at the bottom.';
    }
  }

  // Called every frame with the axes and the buttons of the controller
  feed(axes: readonly number[], buttons: readonly boolean[], now: number) {
    if (this.step === 'done' || this.step === 'kind') return;
    if (!this.started) this.begin(axes, now);
    const elapsed = now - this.stepStart;
    if (this.step === 'range') {
      axes.forEach((value, i) => {
        this.mins[i] = Math.min(this.mins[i] ?? value, value);
        this.maxs[i] = Math.max(this.maxs[i] ?? value, value);
      });
      if (elapsed >= RANGE_TIME) this.goTo('kind', now);
      return;
    }
    if (this.step === 'arm') {
      this.feedArm(buttons, now);
      return;
    }
    if (elapsed < SETTLE_TIME) {
      this.baseline = [...axes];
      return;
    }
    const used = new Set(Object.values(this.found).map((f) => f.index));
    let best = -1;
    let bestMove = MOVE_NEEDED;
    axes.forEach((value, i) => {
      if (used.has(i)) return;
      const move = Math.abs(value - (this.baseline[i] ?? 0));
      if (move > bestMove) {
        bestMove = move;
        best = i;
      }
    });
    if (best < 0) return;
    const delta = (axes[best] ?? 0) - (this.baseline[best] ?? 0);
    // The sign that each stick must give in the simulator when it is pushed the way the step asked: throttle up = +,
    // yaw to the right = - (yaw + turns left), pitch forward = - (pitch + is nose up), roll to the right = +.
    // An axis that goes the other way is inverted.
    const step = this.step as 'throttle' | 'yaw' | 'pitch' | 'roll';
    this.found[step] = { index: best, invert: Math.sign(delta) !== DESIRED_SIGN[step] };
    const next: WizardStep = this.step === 'throttle' ? 'yaw' : this.step === 'yaw' ? 'pitch' : this.step === 'pitch' ? 'roll' : 'range';
    this.goTo(next, now);
  }

  private feedArm(buttons: readonly boolean[], now: number) {
    if (this.armButton === undefined) {
      const index = buttons.findIndex((pressed) => pressed);
      if (index >= 0) {
        this.armButton = index;
        this.armPressedAt = now;
      }
      return;
    }
    const stillPressed = buttons[this.armButton] === true;
    if (!stillPressed) {
      this.armKind = 'button'; // let go quickly: a button
      this.finish();
    } else if (now - this.armPressedAt >= SWITCH_HOLD_TIME) {
      this.armKind = 'switch'; // still on after a while: a switch
      this.finish();
    }
  }

  answerKind(radio: boolean, now: number) {
    if (this.step !== 'kind') return;
    this.throttleStaysPut = radio;
    this.goTo('arm', now);
  }

  skipArm() {
    if (this.step !== 'arm') return;
    this.armButton = undefined;
    this.finish();
  }

  private begin(axes: readonly number[], now: number) {
    this.started = true;
    this.stepStart = now;
    this.baseline = [...axes];
  }

  private goTo(step: WizardStep, now: number) {
    this.step = step;
    this.stepStart = now;
    this.started = true;
  }

  private bind(found: Found): AxisBinding {
    return {
      index: found.index,
      invert: found.invert,
      min: this.mins[found.index] ?? -1,
      max: this.maxs[found.index] ?? 1,
    };
  }

  private finish() {
    const { throttle, yaw, pitch, roll } = this.found;
    if (!throttle || !yaw || !pitch || !roll) return;
    this.result = {
      throttle: this.bind(throttle),
      yaw: this.bind(yaw),
      pitch: this.bind(pitch),
      roll: this.bind(roll),
      throttleStaysPut: this.throttleStaysPut,
      arm: this.armButton === undefined ? DEFAULT_CONTROLLER.arm : { button: this.armButton, kind: this.armKind },
    };
    this.step = 'done';
  }
}
