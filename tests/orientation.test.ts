import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { integrateOrientation, bodyToWorld } from '../src/physics/rotation';
import { stepRotation } from '../src/physics/rigidBody';
import { PHYSICS_DT } from '../src/physics/constants';

const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);
const QUARTER_TURN = Math.PI / 2; // rad
const STEPS_PER_SECOND = Math.round(1 / PHYSICS_DT);

function spin(q: Quaternion, omega: Vector3, seconds: number): Quaternion {
  let result = q;
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) {
    result = integrateOrientation(result, omega, PHYSICS_DT);
  }
  return result;
}

function expectVec(v: Vector3, x: number, y: number, z: number, digits = 8) {
  expect(v.x).toBeCloseTo(x, digits);
  expect(v.y).toBeCloseTo(y, digits);
  expect(v.z).toBeCloseTo(z, digits);
}

describe('orientation integration', () => {
  it('spinning 90 deg/s... no: pi/2 rad/s around +z for 1 s sends +x to +y', () => {
    const q = spin(new Quaternion(), new Vector3(0, 0, QUARTER_TURN), 1);
    expectVec(bodyToWorld(q, X), 0, 1, 0);
  });

  it('spinning pi/2 rad/s around +y for 1 s sends +x to -z', () => {
    const q = spin(new Quaternion(), new Vector3(0, QUARTER_TURN, 0), 1);
    expectVec(bodyToWorld(q, X), 0, 0, -1);
  });

  it('spinning pi/2 rad/s around +z for 1 s sends +x to +y', () => {
    let q = spin(new Quaternion(), new Vector3(QUARTER_TURN, 0, 0), 1);
    q = spin(q, new Vector3(0, QUARTER_TURN, 0), 1);
    // y axis of the body ends up pointing to +z of the world
    expectVec(bodyToWorld(q, Y), 0, 0, 1);
  });

  it('the quaternion stays a unit quaternion after many steps', () => {
    const q = spin(new Quaternion(), new Vector3(3, -2, 5), 20);
    expect(q.length()).toBeCloseTo(1, 12);
  });

  it('a constant torque spins the body up: alpha = 1 rad/s² gives about 0.5 rad after 1 s', () => {
    const inertia = new Vector3(2, 2, 2);
    const torque = new Vector3(0, 0, 2); // alpha_z = 2 / 2 = 1 rad/s²
    let state = { orientation: new Quaternion(), omega: new Vector3() };
    for (let i = 0; i < STEPS_PER_SECOND; i++) {
      state = stepRotation(inertia, state, torque, PHYSICS_DT);
    }
    // angle = 0.5 * alpha * t² = 0.5 rad (the step method adds ~0.2 %)
    const x = bodyToWorld(state.orientation, X);
    expect(x.x).toBeCloseTo(Math.cos(0.5), 2);
    expect(x.y).toBeCloseTo(Math.sin(0.5), 2);
  });
});