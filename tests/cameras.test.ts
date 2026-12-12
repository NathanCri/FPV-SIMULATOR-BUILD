import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  CameraRig,
  FIXED_CAMERA_POSITION,
  targetPose,
} from '../src/render/cameras';
import { createQuadState } from '../src/physics/quadcopter';
import { bodyToWorld, quatFromAxisAngle } from '../src/physics/rotation';

const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);
const Z = new Vector3(0, 0, 1);
const DEG = Math.PI / 180;

function quadAt(x: number, y: number, z: number) {
  const state = createQuadState();
  state.position.set(x, y, z);
  return state;
}

// Direction in which a camera looks (its -z axis) in the world.
function lookDirection(pose: { orientation: Quaternion }): Vector3 {
  return bodyToWorld(pose.orientation, new Vector3(0, 0, -1));
}

function expectVec(v: Vector3, x: number, y: number, z: number, digits = 6) {
  expect(v.x).toBeCloseTo(x, digits);
  expect(v.y).toBeCloseTo(y, digits);
  expect(v.z).toBeCloseTo(z, digits);
}

describe('chase camera', () => {
  it('is 1.4 m behind and 0.5 m above a quad that faces +x', () => {
    const pose = targetPose('chase', quadAt(3, 2, -1));
    expectVec(pose.position, 3 - 1.4, 2 + 0.5, -1);
  });

  it('looks at the quad', () => {
    const state = quadAt(3, 2, -1);
    const pose = targetPose('chase', state);
    const toQuad = state.position.clone().sub(pose.position).normalize();
    expect(lookDirection(pose).dot(toQuad)).toBeCloseTo(1, 6);
  });

  it('follows the heading: after a 90° left turn it is on the +z side', () => {
    const state = quadAt(0, 2, 0);
    state.orientation = quatFromAxisAngle(Y, 90 * DEG); // nose now points to -z
    const pose = targetPose('chase', state);
    expectVec(pose.position, 0, 2.5, 1.4);
  });

  it('does not roll with the quad: a banked quad gives the same camera', () => {
    const level = targetPose('chase', quadAt(0, 2, 0));
    const banked = quadAt(0, 2, 0);
    banked.orientation = quatFromAxisAngle(X, 30 * DEG);
    const pose = targetPose('chase', banked);
    expectVec(pose.position, level.position.x, level.position.y, level.position.z);
  });

  it('never goes under the ground', () => {
    const pose = targetPose('chase', quadAt(0, 0.03, 0));
    expect(pose.position.y).toBeGreaterThanOrEqual(0.15);
  });
});

describe('FPV camera', () => {
  it('sits on the front of the quad', () => {
    const pose = targetPose('fpv', quadAt(1, 2, 3));
    expectVec(pose.position, 1.06, 2.02, 3);
  });

  it('looks forward, tilted 25° up', () => {
    const pose = targetPose('fpv', quadAt(0, 2, 0));
    expectVec(lookDirection(pose), Math.cos(25 * DEG), Math.sin(25 * DEG), 0);
  });

  it('its image "up" tilts back with the camera angle', () => {
    const pose = targetPose('fpv', quadAt(0, 2, 0));
    const up = bodyToWorld(pose.orientation, Y);
    expectVec(up, -Math.sin(25 * DEG), Math.cos(25 * DEG), 0);
  });

  it('is rigidly attached: when the quad banks, the image banks too', () => {
    const state = quadAt(0, 2, 0);
    state.orientation = quatFromAxisAngle(X, 30 * DEG); // bank right
    const pose = targetPose('fpv', state);
    // the right side of the image is always the right side of the quad
    const imageRight = bodyToWorld(pose.orientation, X);
    const quadRight = bodyToWorld(state.orientation, Z);
    expectVec(imageRight, quadRight.x, quadRight.y, quadRight.z);
  });

  it('turns with the heading of the quad', () => {
    const state = quadAt(0, 2, 0);
    state.orientation = quatFromAxisAngle(Y, 90 * DEG);
    const pose = targetPose('fpv', state);
    const look = lookDirection(pose);
    expect(look.x).toBeCloseTo(0, 6);
    expect(look.z).toBeLessThan(-0.9);
  });
});

describe('fixed camera', () => {
  it('stays in the same place however the quad moves', () => {
    const a = targetPose('fixed', quadAt(0, 1, 0));
    const b = targetPose('fixed', quadAt(20, 5, -10));
    expectVec(a.position, FIXED_CAMERA_POSITION.x, FIXED_CAMERA_POSITION.y, FIXED_CAMERA_POSITION.z);
    expectVec(b.position, FIXED_CAMERA_POSITION.x, FIXED_CAMERA_POSITION.y, FIXED_CAMERA_POSITION.z);
  });

  it('always looks at the quad', () => {
    const state = quadAt(20, 5, -10);
    const pose = targetPose('fixed', state);
    const toQuad = state.position.clone().sub(pose.position).normalize();
    expect(lookDirection(pose).dot(toQuad)).toBeCloseTo(1, 6);
  });

  it('zooms in (smaller field of view) when the quad is far away', () => {
    const near = targetPose('fixed', quadAt(3, 1, 3));
    const far = targetPose('fixed', quadAt(60, 5, -40));
    expect(far.fov).toBeLessThan(near.fov);
    expect(far.fov).toBeGreaterThanOrEqual(8);
  });
});

describe('camera rig', () => {
  it('cycles chase -> fpv -> fixed -> chase', () => {
    const rig = new CameraRig();
    expect(rig.mode).toBe('chase');
    rig.nextMode();
    expect(rig.mode).toBe('fpv');
    rig.nextMode();
    expect(rig.mode).toBe('fixed');
    rig.nextMode();
    expect(rig.mode).toBe('chase');
  });

  it('the chase camera follows smoothly: it does not jump when the quad does', () => {
    const rig = new CameraRig();
    rig.update(quadAt(0, 2, 0), 1 / 60);
    const afterJump = rig.update(quadAt(10, 2, 0), 1 / 60);
    const wanted = targetPose('chase', quadAt(10, 2, 0));
    expect(afterJump.position.x).toBeGreaterThan(-1.4); // started to move
    expect(afterJump.position.x).toBeLessThan(wanted.position.x - 5); // but not there yet
  });

  it('the chase camera catches up after a while', () => {
    const rig = new CameraRig();
    rig.update(quadAt(0, 2, 0), 1 / 60);
    let pose = rig.update(quadAt(10, 2, 0), 1 / 60);
    for (let i = 0; i < 180; i++) pose = rig.update(quadAt(10, 2, 0), 1 / 60);
    const wanted = targetPose('chase', quadAt(10, 2, 0));
    expect(pose.position.distanceTo(wanted.position)).toBeLessThan(0.01);
  });

  it('the FPV camera has no delay at all', () => {
    const rig = new CameraRig();
    rig.nextMode(); // fpv
    rig.update(quadAt(0, 2, 0), 1 / 60);
    const pose = rig.update(quadAt(10, 2, 0), 1 / 60);
    expectVec(pose.position, 10.06, 2.02, 0);
  });
});
