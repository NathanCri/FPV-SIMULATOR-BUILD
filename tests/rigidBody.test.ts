import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import {
  boxInertia,
  angularAcceleration,
  stepAngularVelocity,
} from '../src/physics/rigidBody';
import { PHYSICS_DT } from '../src/physics/constants';

const ZERO = new Vector3(0, 0, 0);

function expectVec(v: Vector3, x: number, y: number, z: number) {
  expect(v.x).toBeCloseTo(x, 10);
  expect(v.y).toBeCloseTo(y, 10);
  expect(v.z).toBeCloseTo(z, 10);
}

describe('box inertia', () => {
  it('a 12 kg box of 1 x 2 x 3 m has inertia (13, 10, 5)', () => {
    const i = boxInertia(12, 1, 2, 3);
    expectVec(i, 13, 10, 5);
  });
});

describe('angular dynamics (Euler equations)', () => {
  it('a pure torque gives alpha = torque / inertia', () => {
    const inertia = new Vector3(1, 0.5, 2);
    const torque = new Vector3(0, 2, 0);
    let omega = new Vector3(0, 0, 0);
    for (let i = 0; i < 1 / PHYSICS_DT; i++) {
      omega = stepAngularVelocity(inertia, omega, torque, PHYSICS_DT);
    }
    // alpha_y = 2 / 0.5 = 4 rad/s², so after 1 s omega_y = 4 rad/s
    expectVec(omega, 0, 4, 0);
  });

  it('spinning around a principal axis with no torque never changes', () => {
    const inertia = new Vector3(1, 2, 3);
    const omega = new Vector3(0, 5, 0);
    const alpha = angularAcceleration(inertia, omega, ZERO);
    expectVec(alpha, 0, 0, 0);
  });

  it('a sphere (equal inertia) has no gyroscopic effect', () => {
    const inertia = new Vector3(2, 2, 2);
    const omega = new Vector3(1, 2, 3);
    const alpha = angularAcceleration(inertia, omega, ZERO);
    expectVec(alpha, 0, 0, 0);
  });

  it('spinning around two axes with different inertia creates an acceleration', () => {
    // I = (1, 2, 3), omega = (0, 1, 1): alpha_x = -(3 - 2) * 1 * 1 / 1 = -1
    const alpha = angularAcceleration(
      new Vector3(1, 2, 3),
      new Vector3(0, 1, 1),
      ZERO,
    );
    expectVec(alpha, -1, 0, 0);
  });

  it('matches the vector form: alpha = I^-1 (torque - omega x (I omega))', () => {
    const inertia = new Vector3(1, 2, 3);
    const omega = new Vector3(1, -2, 3);
    const torque = new Vector3(0.5, 0, -1);

    const iOmega = omega.clone().multiply(inertia); // I * omega
    const gyro = omega.clone().cross(iOmega); // omega x (I * omega)
    const expected = torque.clone().sub(gyro).divide(inertia);

    const alpha = angularAcceleration(inertia, omega, torque);
    expectVec(alpha, expected.x, expected.y, expected.z);
  });
});