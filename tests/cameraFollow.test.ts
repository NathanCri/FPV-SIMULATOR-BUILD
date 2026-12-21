import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { PHYSICS_DT } from '../src/physics/constants';
import { createQuadState } from '../src/physics/quadcopter';
import { CameraRig, PLANE_CAMERAS, QUAD_CAMERAS } from '../src/render/cameras';
import type { CameraPose } from '../src/render/cameras';
import { LOST_TIME, SignalLoss } from '../src/render/signalLoss';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;
const FRAME = 1 / 60;

// How far from the center of the picture the vehicle is (degrees) and how far from the camera (m)
function framing(pose: CameraPose, position: Vector3) {
  const toVehicle = position.clone().sub(pose.position);
  const look = new Vector3(0, 0, -1).applyQuaternion(pose.orientation);
  return {
    offCenter: Math.acos(Math.min(1, look.dot(toVehicle.clone().normalize()))) / DEG,
    distance: toVehicle.length(),
  };
}

// A vehicle that moves in a straight line at a constant velocity
function straightLine(rig: CameraRig, velocity: Vector3, seconds: number) {
  const state = createQuadState();
  state.position.set(0, 5, 0);
  state.velocity.copy(velocity);
  let pose = rig.update(state, FRAME, { simDt: FRAME });
  let worst = 0;
  for (let t = 0; t < seconds; t += FRAME) {
    state.position.addScaledVector(velocity, FRAME);
    pose = rig.update(state, FRAME, { simDt: FRAME });
    if (t > 1) worst = Math.max(worst, framing(pose, state.position).offCenter);
  }
  return { pose, state, worst };
}

describe('the chase camera keeps up with a fast vehicle', () => {
  it('a fast climb: the vehicle stays in the middle of the picture, at the same distance', () => {
    for (const speed of [5, 15, 30, 60]) {
      const rig = new CameraRig(QUAD_CAMERAS);
      const { pose, state, worst } = straightLine(rig, new Vector3(0, speed, 0), 4);
      const frame = framing(pose, state.position);
      expect(worst).toBeLessThan(1.5);
      expect(frame.distance).toBeGreaterThan(1.2);
      expect(frame.distance).toBeLessThan(1.7);
    }
  });

  it('flying fast forward or sideways: the same', () => {
    for (const velocity of [new Vector3(40, 0, 0), new Vector3(0, 0, 30), new Vector3(-25, 10, 5)]) {
      const rig = new CameraRig(QUAD_CAMERAS);
      const { pose, state, worst } = straightLine(rig, velocity, 3);
      expect(worst).toBeLessThan(1.5);
      expect(framing(pose, state.position).distance).toBeLessThan(2.2);
    }
  });

  it('the airplane camera, which is faster and farther away, keeps up too', () => {
    const rig = new CameraRig(PLANE_CAMERAS);
    const { pose, state, worst } = straightLine(rig, new Vector3(25, 3, 0), 4);
    expect(worst).toBeLessThan(1.5);
    expect(framing(pose, state.position).distance).toBeLessThan(5);
  });

  it('it also works with a slow frame rate', () => {
    const rig = new CameraRig(QUAD_CAMERAS);
    const state = createQuadState();
    state.position.set(0, 5, 0);
    state.velocity.set(0, 20, 0);
    rig.update(state, 0.1, { simDt: 0.1 });
    let pose = rig.update(state, 0.1, { simDt: 0.1 });
    for (let i = 0; i < 40; i++) {
      state.position.addScaledVector(state.velocity, 0.1);
      pose = rig.update(state, 0.1, { simDt: 0.1 });
    }
    expect(framing(pose, state.position).offCenter).toBeLessThan(1.5);
  });

  it('in the simulation: holding [W] to climb never takes the quad out of the middle', () => {
    const quad = new QuadSimulation();
    const rig = new CameraRig(QUAD_CAMERAS);
    for (let i = 0; i < 30; i++) quad.step(new Set(), PHYSICS_DT);
    let worst = 0;
    const pressed = new Set(['KeyW']);
    for (let frame = 0; frame < 60 * 5; frame++) {
      for (let i = 0; i < Math.round(FRAME / PHYSICS_DT); i++) quad.step(pressed, PHYSICS_DT);
      const pose = rig.update(quad.state, FRAME, { simDt: FRAME });
      if (frame > 30) worst = Math.max(worst, framing(pose, quad.state.position).offCenter);
    }
    expect(worst).toBeLessThan(3);
  });

  it('the camera does not go under the ground when the vehicle dives', () => {
    const rig = new CameraRig(QUAD_CAMERAS);
    const { pose } = straightLine(rig, new Vector3(0, -3, 0), 1.5); // 5 m up, going down 3 m/s: close to the ground at the end
    expect(pose.position.y).toBeGreaterThanOrEqual(QUAD_CAMERAS.chaseMinHeight - 1e-9);
  });

  it('the fixed (tripod) camera aims straight at the vehicle, however fast it goes', () => {
    const rig = new CameraRig(QUAD_CAMERAS);
    rig.mode = 'fixed';
    const { pose, state, worst } = straightLine(rig, new Vector3(0, 30, 0), 3);
    expect(worst).toBeLessThan(0.5);
    expect(pose.position.distanceTo(QUAD_CAMERAS.fixedPosition)).toBeLessThan(1e-9); // and it does not move
    expect(state.position.y).toBeGreaterThan(50);
  });
});

describe('a new drone after the crash', () => {
  it('the signal tells once, when the picture comes back, that it is time to put a new drone at the start', () => {
    const signal = new SignalLoss();
    expect(signal.takeReconnect()).toBe(false);
    signal.trigger();
    signal.update(LOST_TIME - 0.1);
    expect(signal.takeReconnect()).toBe(false);
    signal.update(0.2);
    expect(signal.takeReconnect()).toBe(true);
    expect(signal.takeReconnect()).toBe(false);
    signal.update(5);
    expect(signal.takeReconnect()).toBe(false);
  });

  it('reset clears a pending reconnect', () => {
    const signal = new SignalLoss();
    signal.trigger();
    signal.update(LOST_TIME + 0.1);
    signal.reset();
    expect(signal.takeReconnect()).toBe(false);
  });

  it('a crashed drone that lies upside down is replaced by one that is upright, at the start, with the motors stopped', () => {
    const quad = new QuadSimulation();
    quad.handleKey('KeyM');
    const hold = (keys: string[], seconds: number) => {
      const pressed = new Set(keys);
      for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) quad.step(pressed, PHYSICS_DT);
    };
    hold(['KeyW'], 3);
    // over on its back (put there: with little air drag a flip with the stick goes on turning and ends in any attitude)
    quad.state.orientation.setFromAxisAngle(new Vector3(1, 0, 0), Math.PI);
    quad.state.omega.set(0, 0, 0);
    hold(['KeyS'], 8); // the throttle comes down and it falls
    hold([], 3);
    expect(quad.state.position.y).toBeLessThan(0.1); // crashed
    expect(quad.state.orientation.angleTo(createQuadState().orientation)).toBeGreaterThan(0.3); // and not level
    quad.reset(); // the same call that main makes when the signal comes back
    expect(quad.state.position.x).toBe(0);
    expect(quad.state.position.z).toBe(0);
    expect(quad.state.position.y).toBeCloseTo(0.03, 9);
    expect(quad.state.orientation.angleTo(createQuadState().orientation)).toBe(0);
    expect(quad.state.velocity.length()).toBe(0);
    expect(quad.state.omega.length()).toBe(0);
    hold([], 1);
    expect(quad.state.orientation.angleTo(createQuadState().orientation)).toBeLessThan(0.01);
  });
});
