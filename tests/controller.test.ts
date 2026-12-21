import { describe, expect, it } from 'vitest';
import { DEFAULT_CONTROLLER, normalizeAxis, parseControllerConfig, sticksFromPad } from '../src/control/controllerConfig';
import { ControllerWizard } from '../src/control/controllerWizard';
import { sticksFromAxes } from '../src/control/gamepad';
import { acroThrust, directThrust } from '../src/control/acro';
import { quadParamsFromDrone } from '../src/parts/build';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

// A radio with its channels in AETR order (aileron = roll, elevator = pitch, throttle, rudder = yaw), as a USB joystick.
// Aileron: right = +. Elevator: stick forward = -. Throttle: up = +. Rudder: right = +. The throttle sticks at the bottom.
const radio = (roll: number, pitch: number, throttle: number, yaw: number) => [roll, pitch, throttle, yaw];

// Moves one stick the way the wizard asks, for a second, then lets the wizard see it
function runWizard(radioStyle: boolean, armHeld: boolean) {
  const wizard = new ControllerWizard();
  let t = 0;
  const frames = (axes: number[], buttons: boolean[], seconds: number) => {
    for (let i = 0; i < seconds * 60; i++) {
      t += 1 / 60;
      wizard.feed(axes, buttons, t);
    }
  };
  const rest = radio(0, 0, -1, 0);
  frames(rest, [], 1); // settle
  frames(radio(0, 0, 1, 0), [], 0.3); // throttle up (and it stays)
  const afterThrottle = radio(0, 0, 1, 0);
  frames(afterThrottle, [], 1);
  frames(radio(0, 0, 1, 1), [], 0.3); // yaw right
  frames(radio(0, 0, 1, 0), [], 1);
  frames(radio(0, -1, 1, 0), [], 0.3); // pitch forward = -1 on this radio
  frames(radio(0, 0, 1, 0), [], 1);
  frames(radio(1, 0, 1, 0), [], 0.3); // roll right
  // the range step: all the ends
  for (const axes of [radio(1, 1, 1, 1), radio(-1, -1, -1, -1), radio(1, 1, 1, 1), radio(-1, -1, -1, -1)]) frames(axes, [], 1.3);
  wizard.answerKind(radioStyle, t);
  frames(radio(0, 0, -1, 0), [false, false], 0.2);
  frames(radio(0, 0, -1, 0), [false, false, true], 0.2); // button 2 pressed
  frames(radio(0, 0, -1, 0), armHeld ? [false, false, true] : [false, false, false], armHeld ? 1.5 : 0.3);
  return wizard;
}

describe('the controller setup (calibration)', () => {
  it('the default setup gives what the old standard-layout reader gave', () => {
    const axes = [0.5, -0.8, 0.3, 0.7];
    const a = sticksFromPad(axes, DEFAULT_CONTROLLER);
    const b = sticksFromAxes(axes);
    expect(a.throttle).toBeCloseTo(b.throttle, 6);
    expect(a.yaw).toBeCloseTo(b.yaw, 6);
    expect(a.pitch).toBeCloseTo(b.pitch, 6);
    expect(a.roll).toBeCloseTo(b.roll, 6);
  });

  it('a radio in AETR order with the default setup is wrong (the throttle at rest is a full roll)', () => {
    const sticks = sticksFromPad(radio(0, 0, -1, 0), DEFAULT_CONTROLLER);
    expect(Math.abs(sticks.roll)).toBeGreaterThan(0.9); // axis 2 is read as the roll
  });

  it('the wizard learns the AETR radio: the sticks at rest are all zero and the throttle is at the bottom', () => {
    const wizard = runWizard(true, false);
    expect(wizard.step).toBe('done');
    const config = wizard.config!;
    expect(config.throttle.index).toBe(2);
    expect(config.yaw.index).toBe(3);
    expect(config.pitch.index).toBe(1);
    expect(config.roll.index).toBe(0);
    expect(config.throttleStaysPut).toBe(true);
    const rest = sticksFromPad(radio(0, 0, -1, 0), config);
    expect(rest.throttle).toBeCloseTo(-1, 6);
    expect(rest.roll).toBe(0);
    expect(rest.pitch).toBe(0);
    expect(rest.yaw).toBe(0);
    expect(rest.directThrottle).toBe(true);
  });

  it('the wizard sets the directions: throttle up +, yaw right -, pitch forward -, roll right +', () => {
    const config = runWizard(true, false).config!;
    expect(sticksFromPad(radio(0, 0, 1, 0), config).throttle).toBeCloseTo(1, 6);
    expect(sticksFromPad(radio(0, 0, -1, 1), config).yaw).toBeLessThan(-0.9);
    expect(sticksFromPad(radio(0, -1, -1, 0), config).pitch).toBeLessThan(-0.9);
    expect(sticksFromPad(radio(1, 0, -1, 0), config).roll).toBeGreaterThan(0.9);
  });

  it('a switch that stays on is an arm switch, a button that is let go is a button', () => {
    expect(runWizard(true, true).config!.arm).toEqual({ button: 2, kind: 'switch' });
    expect(runWizard(true, false).config!.arm).toEqual({ button: 2, kind: 'button' });
  });

  it('the ends are measured: a radio that only goes from -0.8 to 0.8 still reaches 1', () => {
    const binding = { index: 0, invert: false, min: -0.8, max: 0.8 };
    expect(normalizeAxis(0.8, binding)).toBeCloseTo(1, 6);
    expect(normalizeAxis(-0.8, binding)).toBeCloseTo(-1, 6);
    expect(normalizeAxis(0, binding)).toBeCloseTo(0, 6);
  });

  it('a broken or half-written saved setup gives the default one', () => {
    expect(parseControllerConfig(null)).toBe(DEFAULT_CONTROLLER);
    expect(parseControllerConfig('not json')).toBe(DEFAULT_CONTROLLER);
    expect(parseControllerConfig(JSON.stringify({ throttle: { index: 1 } }))).toBe(DEFAULT_CONTROLLER);
    const good = runWizard(true, false).config!;
    expect(parseControllerConfig(JSON.stringify(good))).toEqual(good);
  });
});

describe('a radio throttle: zero at the bottom, 100 % at the top, no hover at the middle', () => {
  const sim = new QuadSimulation();
  const params = quadParamsFromDrone(sim.drone);
  const maxSpeed = sim.maxMotorSpeed;

  it('the thrust is the lever: zero at the bottom, more and more up to the top', () => {
    expect(directThrust(params, maxSpeed, 0)).toBe(0);
    const half = directThrust(params, maxSpeed, 0.5);
    const full = directThrust(params, maxSpeed, 1);
    expect(half).toBeCloseTo(full / 2, 6);
    expect(full).toBeGreaterThan(params.mass * 9.81 * 1.2);
    // the hand-centered curve of the game controller keeps the hover at the middle, the radio does not
    expect(acroThrust(params, maxSpeed, 0.5)).toBeCloseTo(params.mass * 9.81, 6);
    expect(directThrust(params, maxSpeed, 0.5)).not.toBeCloseTo(params.mass * 9.81, 1);
  });

  const flyWithRadio = (throttleStick: number, seconds: number) => {
    QuadSimulation.armingRequired = false;
    const quad = new QuadSimulation();
    quad.handleKey('Digit1'); // acro
    quad.setAnalog({ throttle: throttleStick, roll: 0, pitch: 0, yaw: 0, directThrottle: true });
    for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) quad.step(new Set(), PHYSICS_DT);
    return quad;
  };

  it('with the throttle at the bottom the motors are stopped and the drone stays on the ground', () => {
    const quad = flyWithRadio(-1, 2);
    expect(quad.state.position.y).toBeLessThan(0.2);
    expect(Math.max(...quad.motorSpeeds)).toBeLessThan(1);
  });

  it('with the throttle at the top the drone climbs hard', () => {
    const quad = flyWithRadio(1, 1.5);
    expect(quad.state.position.y).toBeGreaterThan(5);
  });
});
