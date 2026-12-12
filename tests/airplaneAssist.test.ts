import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { AttitudeAssist } from '../src/control/airplaneAssist';
import {
  createTrainerPlane,
  stepAirplane,
  trimLevelFlight,
} from '../src/physics/airplane';
import type { AirplaneState } from '../src/physics/airplane';
import { PHYSICS_DT } from '../src/physics/constants';

const DEG = Math.PI / 180;
const plane = createTrainerPlane();
const trim = trimLevelFlight(plane);
if (!trim) throw new Error('the trainer plane must be able to fly level');
const cruise = trim;

function bankOf(state: AirplaneState): number {
  return Math.asin(-new Vector3(0, 0, 1).applyQuaternion(state.orientation).y);
}
function pitchOf(state: AirplaneState): number {
  return Math.asin(new Vector3(1, 0, 0).applyQuaternion(state.orientation).y);
}
function alphaOf(state: AirplaneState): number {
  const v = state.velocity.clone().applyQuaternion(state.orientation.clone().invert());
  return Math.atan2(-v.y, v.x);
}

// Flies with the assist. `sticks(t)` gives [roll, pitch, throttle].
function fly(
  start: AirplaneState,
  seconds: number,
  sticks: (t: number) => [number, number, number],
) {
  const assist = new AttitudeAssist();
  let state = start;
  let maxAlpha = 0;
  let protecting = false;
  for (let i = 1; i <= Math.round(seconds / PHYSICS_DT); i++) {
    const [roll, pitch, throttle] = sticks(i * PHYSICS_DT);
    const help = assist.update(state, roll, pitch, PHYSICS_DT);
    protecting ||= help.protecting;
    state = stepAirplane(plane, state, PHYSICS_DT, {
      throttle,
      elevator: help.elevator,
      aileron: help.aileron,
      rudder: 0,
    });
    maxAlpha = Math.max(maxAlpha, alphaOf(state));
  }
  return { state, maxAlpha, protecting };
}

describe('assisted flight', () => {
  it('with the sticks centered it keeps the wings level and the altitude almost constant', () => {
    const { state } = fly(cruise.state, 10, () => [0, 0, cruise.throttle]);
    expect(Math.abs(bankOf(state)) / DEG).toBeLessThan(0.5);
    expect(Math.abs(state.position.y)).toBeLessThan(2);
  });

  it('roll stick to the right banks to the right, up to the maximum bank (45 deg)', () => {
    const { state } = fly(cruise.state, 3, () => [1, 0, cruise.throttle]);
    expect(bankOf(state) / DEG).toBeGreaterThan(40);
    expect(bankOf(state) / DEG).toBeLessThan(50);
  });

  it('half stick gives half the bank, and to the left it banks to the left', () => {
    const half = fly(cruise.state, 4, () => [0.5, 0, cruise.throttle]).state;
    expect(bankOf(half) / DEG).toBeGreaterThan(18);
    expect(bankOf(half) / DEG).toBeLessThan(27);
    const left = fly(cruise.state, 4, () => [-0.5, 0, cruise.throttle]).state;
    expect(bankOf(left) / DEG).toBeCloseTo(-bankOf(half) / DEG, 0);
  });

  it('when the stick comes back to the center the wings level by themselves', () => {
    const { state } = fly(cruise.state, 8, (t) => [t < 3 ? 1 : 0, 0, cruise.throttle]);
    expect(Math.abs(bankOf(state)) / DEG).toBeLessThan(1);
  });

  it('pitch stick: pull = climb, push = descend (the climb is limited by the stall protection)', () => {
    const up = fly(cruise.state, 4, () => [0, 1, cruise.throttle]).state;
    expect(up.velocity.y).toBeGreaterThan(0.8);
    expect(up.position.y).toBeGreaterThan(2);
    const down = fly(cruise.state, 4, () => [0, -1, cruise.throttle]).state;
    expect(down.velocity.y).toBeLessThan(-1.5);
    expect(down.position.y).toBeLessThan(-4);
    // with more throttle the same pull climbs faster
    const strong = fly(cruise.state, 4, () => [0, 1, 1]).state;
    expect(strong.velocity.y).toBeGreaterThan(up.velocity.y);
  });

  it('after a pull the airplane levels off by itself: the climb rate goes back to zero', () => {
    const { state } = fly(cruise.state, 14, (t) => [0, t < 2 ? 1 : 0, cruise.throttle]);
    expect(Math.abs(state.velocity.y)).toBeLessThan(0.5);
    expect(state.velocity.length()).toBeGreaterThan(9);
    // it climbed while the stick was pulled, and then it stayed up there
    expect(state.position.y).toBeGreaterThan(2);
  });

  it('altitude hold: hands off it keeps the altitude at any throttle that can sustain it', () => {
    for (const throttle of [cruise.throttle, 0.9, 1]) {
      // The same flight twice: after 12 s (the speed has settled) and after 22 s.
      const settled = fly(cruise.state, 12, () => [0, 0, throttle]).state;
      const later = fly(cruise.state, 22, () => [0, 0, throttle]).state;
      expect(Math.abs(later.position.y - settled.position.y)).toBeLessThan(1);
      expect(Math.abs(later.velocity.y)).toBeLessThan(0.3);
    }
  });

  it('on the ground, with the stick centered, the nose stays down; pulling raises it', () => {
    const resting: AirplaneState = { ...cruise.state, position: new Vector3(0, 0.1, 0) };
    resting.orientation = new Quaternion();
    resting.velocity = new Vector3(10, 0, 0);
    const centered = new AttitudeAssist().update(resting, 0, 0, PHYSICS_DT, true);
    expect(Math.abs(centered.elevator)).toBeLessThan(0.05);
    const pulled = new AttitudeAssist().update(resting, 0, 1, PHYSICS_DT, true);
    expect(pulled.elevator).toBeGreaterThan(0.1);
  });

  it('stall protection: full pull with the motor off never goes far past the limit', () => {
    const { maxAlpha, protecting, state } = fly(cruise.state, 10, () => [0, 1, 0]);
    expect(protecting).toBe(true);
    expect(maxAlpha / DEG).toBeLessThan(9);
    // and it is still flying: it did not drop out of the sky like in a stall
    expect(state.velocity.length()).toBeGreaterThan(6);
  });

  it('without the assist, the same full pull (elevator at 1.0) goes past 10 deg', () => {
    // (the same maneuver, but with the elevator directly at full stick)
    let state = cruise.state;
    let maxAlpha = 0;
    for (let i = 0; i < 5 * 500; i++) {
      state = stepAirplane(plane, state, PHYSICS_DT, { throttle: 0, elevator: 1, aileron: 0, rudder: 0 });
      maxAlpha = Math.max(maxAlpha, alphaOf(state));
    }
    expect(maxAlpha / DEG).toBeGreaterThan(10);
  });

  it('a banked turn does not lose much altitude (the elevator compensates)', () => {
    const { state } = fly(cruise.state, 6, () => [0.6, 0, cruise.throttle]);
    expect(state.position.y).toBeGreaterThan(-6); // less than 1 m/s of sink
  });

  it('recovers from a strong disturbance (rolled 60 deg and nose down 20 deg)', () => {
    const upset: AirplaneState = {
      ...cruise.state,
      position: new Vector3(0, 100, 0),
      orientation: new Quaternion()
        .setFromAxisAngle(new Vector3(0, 0, 1), -20 * DEG)
        .multiply(new Quaternion()), // pitch
      omega: new Vector3(),
    };
    // add the roll around the body x axis
    upset.orientation = upset.orientation.multiply(new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), 60 * DEG));
    upset.velocity = new Vector3(12, -4, 0);
    const { state } = fly(upset, 10, () => [0, 0, cruise.throttle]);
    expect(Math.abs(bankOf(state)) / DEG).toBeLessThan(3);
    expect(Math.abs(pitchOf(state)) / DEG).toBeLessThan(15);
  });
});
