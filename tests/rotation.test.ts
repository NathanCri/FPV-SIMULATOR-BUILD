import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  quatFromAxisAngle,
  bodyToWorld,
  worldToBody,
} from '../src/physics/rotation';

const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);
const Z = new Vector3(0, 0, 1);
const QUARTER_TURN = Math.PI / 2; // 90 degrees

function expectVec(v: Vector3, x: number, y: number, z: number) {
  expect(v.x).toBeCloseTo(x, 10);
  expect(v.y).toBeCloseTo(y, 10);
  expect(v.z).toBeCloseTo(z, 10);
}

describe('quaternion rotations (right-hand rule)', () => {
  it('the identity quaternion changes nothing', () => {
    const v = bodyToWorld(new Quaternion(), new Vector3(1, 2, 3));
    expectVec(v, 1, 2, 3);
  });

  it('90 degrees around +y sends +x to -z', () => {
    const q = quatFromAxisAngle(Y, QUARTER_TURN);
    expectVec(bodyToWorld(q, X), 0, 0, -1);
  });

  it('90 degrees around +x sends +y to +z', () => {
    const q = quatFromAxisAngle(X, QUARTER_TURN);
    expectVec(bodyToWorld(q, Y), 0, 0, 1);
  });

  it('90 degrees around +z sends +x to +y', () => {
    const q = quatFromAxisAngle(Z, QUARTER_TURN);
    expectVec(bodyToWorld(q, X), 0, 1, 0);
  });

  it('two 90 degree turns around +y make a 180 degree turn', () => {
    const q = quatFromAxisAngle(Y, QUARTER_TURN);
    const half = q.clone().multiply(q);
    expectVec(bodyToWorld(half, X), -1, 0, 0);
  });

  it('the order of rotations matters', () => {
    const qx = quatFromAxisAngle(X, QUARTER_TURN);
    const qy = quatFromAxisAngle(Y, QUARTER_TURN);

    // x first, then y
    const xThenY = qy.clone().multiply(qx);
    expectVec(bodyToWorld(xThenY, Y), 1, 0, 0);

    // y first, then x
    const yThenX = qx.clone().multiply(qy);
    expectVec(bodyToWorld(yThenX, Y), 0, 0, 1);
  });

  it('worldToBody undoes bodyToWorld', () => {
    const q = quatFromAxisAngle(new Vector3(1, 2, 3), 0.7);
    const v = new Vector3(4, -5, 6);
    const back = worldToBody(q, bodyToWorld(q, v));
    expectVec(back, 4, -5, 6);
  });

  it('a rotation never changes the length of a vector', () => {
    const q = quatFromAxisAngle(new Vector3(-2, 1, 5), 2.3);
    const v = new Vector3(3, 4, 12); // length 13
    expect(bodyToWorld(q, v).length()).toBeCloseTo(13, 10);
  });
});