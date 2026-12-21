import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { DEFAULT_MOUSE_SENSITIVITY, MAX_MOUSE_SENSITIVITY, MIN_MOUSE_SENSITIVITY, MOUSE_PIXELS_FOR_FULL_STICK, MouseStick } from '../src/control/mouseStick';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const run = (sim: QuadSimulation, keys: string[], seconds: number) => {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
};
// The mouse moves a little at each step, like a hand: pixels per second
const runMouse = (sim: QuadSimulation, dxPerSecond: number, dyPerSecond: number, seconds: number, keys: string[] = []) => {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) {
    sim.lookMove(dxPerSecond * PHYSICS_DT, dyPerSecond * PHYSICS_DT);
    sim.step(pressed, PHYSICS_DT);
  }
};
const heading = (sim: QuadSimulation) => {
  const nose = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
  return (Math.atan2(-nose.z, nose.x) * 180) / Math.PI;
};
const bank = (sim: QuadSimulation) => {
  const right = new Vector3(0, 0, 1).applyQuaternion(sim.state.orientation);
  return (-Math.asin(right.y) * 180) / Math.PI;
};

// A drone with the radio keys (what main turns on), armed unless the arming step is asked for
function radioDrone(arming = false): QuadSimulation {
  QuadSimulation.radioControlsByDefault = true;
  QuadSimulation.armingRequired = arming;
  try {
    const sim = new QuadSimulation();
    sim.mouseSensitivity = 1; // the tests of the mouse use a sensitivity of 1 (the default is lower, see below)
    return sim;
  } finally {
    QuadSimulation.radioControlsByDefault = false;
    QuadSimulation.armingRequired = false;
  }
}

// Hovering at about 8 m, angle mode
function hovering(): QuadSimulation {
  const sim = radioDrone();
  run(sim, ['KeyW'], 2.2);
  run(sim, [], 2.5);
  return sim;
}

describe('the radio keys: [W/S] throttle, [A/D] yaw, arrows pitch / roll', () => {
  it('[W] climbs at about 5 m/s, [S] sinks at about 4 m/s and letting go holds the height', () => {
    const sim = radioDrone();
    run(sim, ['KeyW'], 3);
    expect(sim.state.velocity.y).toBeGreaterThan(4.4);
    expect(sim.state.velocity.y).toBeLessThan(5.4);
    run(sim, [], 3);
    expect(Math.abs(sim.state.velocity.y)).toBeLessThan(0.3);
    const height = sim.state.position.y;
    run(sim, [], 2);
    expect(Math.abs(sim.state.position.y - height)).toBeLessThan(0.3);
    run(sim, ['KeyS'], 1.5);
    expect(sim.state.velocity.y).toBeLessThan(-3.2);
    expect(sim.state.velocity.y).toBeGreaterThan(-5.2); // (a little over 4: with less air drag the speed overshoots a bit)
  });

  it('[A] turns left and [D] turns right, and the drone does not slide', () => {
    const sim = hovering();
    const start = heading(sim);
    run(sim, ['KeyA'], 1);
    const left = heading(sim) - start;
    expect(left).toBeGreaterThan(40);
    run(sim, ['KeyD'], 2);
    expect(heading(sim) - start).toBeLessThan(left - 40);
    run(sim, [], 1.5);
    expect(Math.hypot(sim.state.velocity.x, sim.state.velocity.z)).toBeLessThan(1.5);
  });

  it('the arrows: up forward, down backward, right / left bank to that side', () => {
    const forward = hovering();
    run(forward, ['ArrowUp'], 2);
    expect(forward.state.velocity.x).toBeGreaterThan(3);
    const back = hovering();
    run(back, ['ArrowDown'], 2);
    expect(back.state.velocity.x).toBeLessThan(-3);
    const right = hovering();
    run(right, ['ArrowRight'], 2);
    expect(right.state.velocity.z).toBeGreaterThan(3);
    const left = hovering();
    run(left, ['ArrowLeft'], 2);
    expect(left.state.velocity.z).toBeLessThan(-3);
  });

  it('[Shift] is the precision key: the tilt is smaller while it is held', () => {
    const normal = hovering();
    run(normal, ['ArrowUp'], 2);
    const precise = hovering();
    run(precise, ['ArrowUp', 'ShiftLeft'], 2);
    expect(precise.state.velocity.x).toBeGreaterThan(0.5);
    expect(precise.state.velocity.x).toBeLessThan(0.7 * normal.state.velocity.x);
    expect(precise.modeLabel).toContain('PRECISION');
  });
});

describe('the mouse is a pitch / roll stick', () => {
    it('the mouse is off at the start with the radio keys, and [L] turns it on and off', () => {
    const sim = radioDrone();
    expect(sim.lookActive).toBe(false);
    sim.handleKey('KeyL');
    expect(sim.lookActive).toBe(true);
    expect(sim.lookAim).toBeUndefined(); // it is a stick, not the mouse look
    expect(sim.title).not.toContain('mouse look');
    sim.handleKey('KeyL');
    expect(sim.lookActive).toBe(false);
  });

  it('to the right banks right, to the left banks left, forward goes forward, back goes back', () => {
    const right = hovering();
    runMouse(right, 250, 0, 1.2);
    expect(right.state.velocity.z).toBeGreaterThan(1.5);
    const left = hovering();
    runMouse(left, -250, 0, 1.2);
    expect(left.state.velocity.z).toBeLessThan(-1.5);
    const forward = hovering();
    runMouse(forward, 0, -250, 1.2);
    expect(forward.state.velocity.x).toBeGreaterThan(1.5);
    const back = hovering();
    runMouse(back, 0, 250, 1.2);
    expect(back.state.velocity.x).toBeLessThan(-1.5);
  });

  it('the stick goes back to the center when the mouse stops, and the drone levels itself', () => {
    const sim = hovering();
    runMouse(sim, 300, 0, 0.8);
    expect(Math.abs(bank(sim))).toBeGreaterThan(4);
    run(sim, [], 3);
    expect(Math.abs(bank(sim))).toBeLessThan(1);
    expect(sim.stickDisplay.rightX).toBeCloseTo(0, 1);
  });

  it('the stick display follows the mouse', () => {
    const sim = hovering();
    runMouse(sim, 300, 0, 0.3);
    expect(sim.stickDisplay.rightX).toBeGreaterThan(0.2);
  });

  it('in acro the mouse also pitches and rolls (as a rate)', () => {
    const sim = hovering();
    sim.handleKey('Digit1');
    let slowest = 0;
    for (let i = 0; i < 250; i++) {
      sim.lookMove(0, -0.8);
      sim.step(new Set(), PHYSICS_DT);
      slowest = Math.min(slowest, sim.state.omega.z); // nose down is a negative pitch rate
    }
    expect(slowest).toBeLessThan(-0.8);
    sim.handleKey('Digit2');
    run(sim, [], 4);
    const roll = hovering();
    roll.handleKey('Digit1');
    let fastest = 0;
    for (let i = 0; i < 250; i++) {
      roll.lookMove(0.8, 0);
      roll.step(new Set(), PHYSICS_DT);
      fastest = Math.max(fastest, roll.state.omega.x); // roll to the right is positive
    }
    expect(fastest).toBeGreaterThan(0.8);
  });

  it('MouseStick: it adds the movement, keeps within a full stick and eases back', () => {
    const stick = new MouseStick();
    stick.sensitivity = 1;
    stick.move(MOUSE_PIXELS_FOR_FULL_STICK / 2, -MOUSE_PIXELS_FOR_FULL_STICK * 3);
    const first = stick.update(0.002);
    expect(first.roll).toBeGreaterThan(0.45);
    expect(first.roll).toBeLessThan(0.5);
    expect(first.pitch).toBeLessThan(-0.99);
    expect(first.pitch).toBeGreaterThanOrEqual(-1);
    let last = first;
    for (let i = 0; i < 2500; i++) last = stick.update(0.002);
    expect(Math.abs(last.roll)).toBeLessThan(0.05);
    stick.move(1000, 1000);
    stick.reset();
    expect(stick.update(0.002)).toEqual({ roll: 0, pitch: 0 });
  });
});

describe('acro with the radio keys', () => {
  it('[W] / [S] move the throttle and letting go goes back to the hover', () => {
    const sim = hovering();
    sim.handleKey('Digit1');
    run(sim, [], 2);
    expect(Math.abs(sim.state.velocity.y)).toBeLessThan(1);
    const height = sim.state.position.y;
    run(sim, ['KeyW'], 1);
    expect(sim.state.velocity.y).toBeGreaterThan(2);
    run(sim, [], 1.5); // the throttle is back at the middle: the climb is only slowed down by the air
    expect(sim.state.velocity.y).toBeGreaterThan(2); // (little air drag: like a real quad, it goes on climbing)
    run(sim, ['KeyS'], 0.7);
    run(sim, [], 4);
    expect(sim.state.position.y).toBeGreaterThan(height - 3);
    expect(Math.abs(sim.thrustG - 1)).toBeLessThan(0.1); // letting go: the throttle is at the hover again
  });

  it('on the ground it stays until [W] is pressed, and then it takes off', () => {
    const sim = radioDrone();
    sim.handleKey('Digit1');
    run(sim, [], 2);
    expect(sim.state.position.y).toBeLessThan(0.1);
    run(sim, ['KeyW'], 1);
    expect(sim.state.position.y).toBeGreaterThan(0.5);
  });

  it('[Shift] is the precision key in acro too (not full throttle)', () => {
    const sim = radioDrone();
    sim.handleKey('Digit1');
    run(sim, ['ShiftLeft'], 1);
    expect(sim.state.position.y).toBeLessThan(0.1);
    expect(sim.modeLabel).toContain('PRECISION');
  });
});

describe('[X] throttle to zero, [Space] arm / disarm, [1] [2] [M] modes', () => {
  it('[X] cuts the thrust while it is held (angle and acro), and the flight goes on when it is let go', () => {
    const sim = hovering();
    run(sim, ['KeyX'], 0.6);
    expect(sim.thrustG).toBeLessThan(0.2);
    expect(sim.state.velocity.y).toBeLessThan(-3);
    run(sim, [], 1);
    run(sim, [], 3);
    expect(sim.state.velocity.y).toBeGreaterThan(-1);
    const acro = hovering();
    acro.handleKey('Digit1');
    run(acro, ['KeyX'], 0.6);
    expect(acro.thrustG).toBeLessThan(0.2);
    expect(acro.state.velocity.y).toBeLessThan(-3);
  });

  it('the drone starts disarmed when the simulation asks for it, [W] does nothing, [Space] arms it', () => {
    const sim = radioDrone(true);
    expect(sim.armed).toBe(false);
    expect(sim.modeLabel).toContain('DISARMED');
    run(sim, ['KeyW', 'ArrowUp'], 2);
    expect(sim.state.position.y).toBeLessThan(0.1);
    expect(sim.thrustG).toBe(0);
    sim.handleKey('Space');
    expect(sim.armed).toBe(true);
    expect(sim.modeLabel).not.toContain('DISARMED');
    run(sim, ['KeyW'], 2);
    expect(sim.state.position.y).toBeGreaterThan(3);
  });

  it('[Space] in the air stops the motors, and a reset puts it back to disarmed', () => {
    const sim = radioDrone(true);
    sim.handleKey('Space');
    run(sim, ['KeyW'], 2);
    run(sim, [], 1);
    const height = sim.state.position.y;
    sim.handleKey('Space');
    run(sim, [], 1);
    expect(sim.state.position.y).toBeLessThan(height - 2);
    expect(sim.thrustG).toBeLessThan(0.05);
    sim.reset();
    expect(sim.armed).toBe(false);
  });

  it('arming again in the air takes control without a jump', () => {
    const sim = radioDrone();
    run(sim, ['KeyW'], 2);
    run(sim, ['KeyA'], 0.5);
    sim.handleKey('Space');
    run(sim, [], 0.2);
    sim.handleKey('Space');
    run(sim, [], 2);
    expect(sim.armed).toBe(true);
    expect(Math.abs(bank(sim))).toBeLessThan(5);
  });

  it('[1] acro, [2] angle, [3] horizon, [4] position hold and [M] the next one in that order', () => {
    const sim = radioDrone();
    expect(sim.modeLabel).toBe('ANGLE');
    sim.handleKey('Digit1');
    expect(sim.modeLabel).toBe('ACRO');
    sim.handleKey('Digit1');
    expect(sim.modeLabel).toBe('ACRO');
    sim.handleKey('Digit3');
    expect(sim.modeLabel).toBe('HORIZON');
    sim.handleKey('Digit4');
    expect(sim.modeLabel).toBe('POS HOLD');
    sim.handleKey('Digit2');
    expect(sim.modeLabel).toBe('ANGLE');
    for (const next of ['HORIZON', 'POS HOLD', 'ACRO', 'ANGLE']) {
      sim.handleKey('KeyM');
      expect(sim.modeLabel).toBe(next);
    }
  });

  it('[J] goes to the game keys and back to the radio keys', () => {
    const sim = radioDrone();
    sim.handleKey('KeyJ'); // game keys: [W] flies forward without climbing
    run(sim, ['KeyW'], 1);
    expect(sim.state.position.y).toBeLessThan(0.1);
    expect(sim.help[0]).toContain('forward/back');
    sim.handleKey('KeyJ'); // radio keys: [W] climbs
    run(sim, ['KeyW'], 1.5);
    expect(sim.state.position.y).toBeGreaterThan(1);
    expect(sim.help.join(' ')).toContain('[Space] arm/disarm');
  });
});

describe('[W] / [S] work like [A] / [D]: active only while they are held', () => {
  it('in acro the throttle stick moves out and comes back to the center at the speed of the yaw stick', () => {
    const sim = hovering();
    sim.handleKey('Digit1');
    run(sim, ['KeyW', 'KeyA'], 0.2);
    const throttleOut = sim.stickDisplay.leftY;
    const yawOut = Math.abs(sim.stickDisplay.leftX);
    expect(throttleOut).toBeGreaterThan(0.3);
    expect(throttleOut).toBeCloseTo(yawOut, 1); // both sticks are at the same place after the same time
    run(sim, [], 0.5); // let go: both are back at the center
    expect(Math.abs(sim.stickDisplay.leftY)).toBeLessThan(0.02);
    expect(Math.abs(sim.stickDisplay.leftX)).toBeLessThan(0.02);
    run(sim, ['KeyS'], 0.2);
    expect(sim.stickDisplay.leftY).toBeLessThan(-0.3);
    run(sim, [], 0.5);
    expect(Math.abs(sim.stickDisplay.leftY)).toBeLessThan(0.02);
  });
});

describe('the sensitivity of the mouse', () => {
  const freshDrone = () => {
    QuadSimulation.radioControlsByDefault = true;
    try {
      return new QuadSimulation();
    } finally {
      QuadSimulation.radioControlsByDefault = false;
    }
  };

  it('starts low: the same mouse move pushes the stick less than with a sensitivity of 1', () => {
    expect(DEFAULT_MOUSE_SENSITIVITY).toBeLessThan(0.5);
    const normal = freshDrone();
    expect(normal.mouseSensitivity).toBe(DEFAULT_MOUSE_SENSITIVITY);
    const full = freshDrone();
    full.mouseSensitivity = 1;
    for (const sim of [normal, full]) {
      sim.handleKey('Digit1');
      sim.lookMove(100, 0);
      sim.step(new Set(), PHYSICS_DT);
    }
    expect(normal.stickDisplay.rightX).toBeGreaterThan(0.1);
    expect(normal.stickDisplay.rightX).toBeLessThan(0.45 * full.stickDisplay.rightX);
  });

  it('[ and ] change it by steps and it stays between the limits; it is in the text of the screen', () => {
    const sim = freshDrone();
    sim.handleKey('BracketRight');
    expect(sim.mouseSensitivity).toBeCloseTo(DEFAULT_MOUSE_SENSITIVITY * 1.25, 5);
    sim.handleKey('BracketLeft');
    sim.handleKey('BracketLeft');
    expect(sim.mouseSensitivity).toBeCloseTo(DEFAULT_MOUSE_SENSITIVITY / 1.25, 5);
    for (let i = 0; i < 30; i++) sim.handleKey('BracketLeft');
    expect(sim.mouseSensitivity).toBe(MIN_MOUSE_SENSITIVITY);
    for (let i = 0; i < 40; i++) sim.handleKey('BracketRight');
    expect(sim.mouseSensitivity).toBe(MAX_MOUSE_SENSITIVITY);
    expect(sim.infoLines().join('\n')).toContain('Mouse sensitivity: 3.00');
  });

  it('[Shift] makes the mouse half as strong in acro too', () => {
    const push = (keys: string[]) => {
      const sim = freshDrone();
      sim.mouseSensitivity = 1;
      sim.handleKey('Digit1');
      sim.lookMove(60, 0);
      sim.step(new Set(keys), PHYSICS_DT);
      return sim.stickDisplay.rightX;
    };
    expect(push(['ShiftLeft'])).toBeCloseTo(0.5 * push([]), 2);
  });
});
