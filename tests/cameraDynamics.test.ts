import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { CameraDynamics, EFFECT_SCALE, MOUNT, vibration } from '../src/render/cameraDynamics';
import type { CameraEffects } from '../src/render/cameraDynamics';
import { CameraRig, PLANE_CAMERAS, QUAD_CAMERAS, pitchAndRoll, targetPose } from '../src/render/cameras';
import { createQuadState } from '../src/physics/quadcopter';
import { bodyToWorld, quatFromAxisAngle } from '../src/physics/rotation';

const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);
const Z = new Vector3(0, 0, 1);
const DEG = Math.PI / 180;
const FRAME = 1 / 60;

// Runs the mount for some time with a constant acceleration (body axes) and returns the last offsets
function run(accel: Vector3, seconds: number, level: CameraEffects = 'normal', throttle = 0) {
  const mount = new CameraDynamics();
  let offsets = mount.step(FRAME, new Vector3(), throttle, 0, level);
  for (let t = 0; t < seconds; t += FRAME) offsets = mount.step(FRAME, accel, throttle, 0, level);
  return offsets;
}

describe('the camera mount (spring)', () => {
  it('at rest nothing moves', () => {
    const o = run(new Vector3(), 3);
    for (const value of Object.values(o)) expect(Math.abs(value)).toBe(0);
  });

  it('accelerating forward tilts the view up; slowing down tilts it down', () => {
    expect(run(new Vector3(15, 0, 0), 2).pitch).toBeCloseTo(15 * MOUNT.pitchGain, 3);
    expect(run(new Vector3(-15, 0, 0), 2).pitch).toBeCloseTo(-15 * MOUNT.pitchGain, 3);
  });

  it('accelerating up pushes the camera down; falling lifts it', () => {
    expect(run(new Vector3(0, 30, 0), 2).lift).toBeCloseTo(-30 * MOUNT.liftGain, 3);
    expect(run(new Vector3(0, -9, 0), 2).lift).toBeGreaterThan(0);
  });

  it('accelerating to the right leans the view to the left (left side down)', () => {
    expect(run(new Vector3(0, 0, 10), 2).roll).toBeLessThan(0);
    expect(run(new Vector3(0, 0, -10), 2).roll).toBeGreaterThan(0);
  });

  it('it is a spring: it overshoots and then settles', () => {
    const mount = new CameraDynamics();
    const accel = new Vector3(20, 0, 0);
    let peak = 0;
    let last = 0;
    for (let t = 0; t < 3; t += FRAME) {
      last = mount.step(FRAME, accel, 0, 0, 'normal').pitch;
      peak = Math.max(peak, last);
    }
    const settled = 20 * MOUNT.pitchGain;
    expect(peak).toBeGreaterThan(settled * 1.1); // the swing goes past
    expect(peak).toBeLessThan(settled * 1.6); // but it is damped
    expect(last).toBeCloseTo(settled, 3);
  });

  it('when the push stops, the camera comes back to the middle', () => {
    const mount = new CameraDynamics();
    for (let t = 0; t < 1; t += FRAME) mount.step(FRAME, new Vector3(20, 10, 5), 0, 0, 'normal');
    let o = mount.step(FRAME, new Vector3(), 0, 0, 'normal');
    for (let t = 0; t < 4; t += FRAME) o = mount.step(FRAME, new Vector3(), 0, 0, 'normal');
    expect(Math.abs(o.pitch)).toBeLessThan(1e-4);
    expect(Math.abs(o.roll)).toBeLessThan(1e-4);
    expect(Math.abs(o.lift)).toBeLessThan(1e-4);
  });

  it('a crash does not throw the camera away: the acceleration is limited', () => {
    const o = run(new Vector3(100000, 0, 0), 2);
    expect(o.pitch).toBeLessThan(MOUNT.maxAcceleration * MOUNT.pitchGain * 1.01);
  });

  it('a slow frame is still stable', () => {
    const mount = new CameraDynamics();
    for (let i = 0; i < 20; i++) {
      const o = mount.step(0.1, new Vector3(50, 0, 0), 0, 0, 'normal');
      expect(Math.abs(o.pitch)).toBeLessThan(0.5);
    }
  });

  it('the vibration grows with the throttle and is zero without it', () => {
    const rms = (throttle: number) => {
      const mount = new CameraDynamics();
      let sum = 0;
      const n = 600;
      for (let i = 0; i < n; i++) sum += mount.step(FRAME, new Vector3(), throttle, 0, 'normal').pitch ** 2;
      return Math.sqrt(sum / n);
    };
    expect(rms(0)).toBe(0);
    expect(rms(0.5)).toBeGreaterThan(0);
    expect(rms(1)).toBeGreaterThan(rms(0.5) * 2);
    expect(rms(1)).toBeLessThan(MOUNT.vibrationPitch); // a small shake, not a storm
  });

  it('the vibration is the same on every run', () => {
    expect(vibration(1.234, 0)).toBe(vibration(1.234, 0));
    expect(vibration(1.234, 0)).not.toBe(vibration(1.234, 1));
    for (let t = 0; t < 10; t += 0.013) expect(Math.abs(vibration(t, 2))).toBeLessThan(2);
  });

  it('the field of view opens with the speed, up to a limit', () => {
    const fov = (speed: number) => new CameraDynamics().step(FRAME, new Vector3(), 0, speed, 'normal').fovAdd;
    expect(fov(0)).toBe(0);
    expect(fov(10)).toBeCloseTo(MOUNT.fovPerSpeed / 2, 9);
    expect(fov(100)).toBeCloseTo(MOUNT.fovPerSpeed, 9);
  });

  it('the levels scale the effects: off is nothing, strong is more than normal', () => {
    const pitch = (level: CameraEffects) => run(new Vector3(15, 0, 0), 2, level, 1).pitch;
    const off = run(new Vector3(15, 0, 0), 2, 'off', 1);
    for (const value of Object.values(off)) expect(Math.abs(value)).toBe(0);
    expect(Math.abs(pitch('subtle'))).toBeLessThan(Math.abs(pitch('normal')));
    expect(Math.abs(pitch('strong'))).toBeGreaterThan(Math.abs(pitch('normal')));
    expect(EFFECT_SCALE.off).toBe(0);
  });

  it('reset forgets the swing', () => {
    const mount = new CameraDynamics();
    for (let t = 0; t < 0.5; t += FRAME) mount.step(FRAME, new Vector3(20, 0, 0), 0, 0, 'normal');
    mount.reset();
    expect(mount.step(FRAME, new Vector3(), 0, 0, 'normal').pitch).toBe(0);
  });
});

describe('pitch and roll of the vehicle', () => {
  it('reads nose up and right side down as positive', () => {
    const up = createQuadState();
    up.orientation = quatFromAxisAngle(Z, 20 * DEG);
    expect(pitchAndRoll(up).pitch).toBeCloseTo(20 * DEG, 9);
    const down = createQuadState();
    down.orientation = quatFromAxisAngle(X, 30 * DEG);
    expect(pitchAndRoll(down).roll).toBeCloseTo(30 * DEG, 9);
    expect(pitchAndRoll(down).pitch).toBeCloseTo(0, 9);
  });
});

describe('the chase camera swings with the vehicle', () => {
  const center = (state: ReturnType<typeof createQuadState>, follow = { pitch: 0, roll: 0 }) =>
    targetPose('chase', state, QUAD_CAMERAS, follow);

  it('with no follow it is the old camera', () => {
    const state = createQuadState();
    state.position.set(0, 2, 0);
    const pose = center(state);
    expect(pose.position.x).toBeCloseTo(-1.4, 9);
    expect(pose.position.y).toBeCloseTo(2.5, 9);
  });

  it('nose up: the camera goes down behind the vehicle, on a circle of the same size', () => {
    const state = createQuadState();
    state.position.set(0, 3, 0);
    const level = center(state);
    const up = center(state, { pitch: 20 * DEG, roll: 0 });
    expect(up.position.y).toBeLessThan(level.position.y);
    const distance = (p: Vector3) => Math.hypot(p.x, p.y - 3);
    expect(distance(up.position)).toBeCloseTo(distance(level.position), 9);
    // and it looks up at the vehicle
    const look = bodyToWorld(up.orientation, new Vector3(0, 0, -1));
    expect(look.y).toBeGreaterThan(0);
  });

  it('nose down: the camera goes up', () => {
    const state = createQuadState();
    state.position.set(0, 3, 0);
    expect(center(state, { pitch: -20 * DEG, roll: 0 }).position.y).toBeGreaterThan(center(state).position.y);
  });

  it('banking: the horizon of the camera tilts the same way', () => {
    const state = createQuadState();
    state.position.set(0, 3, 0);
    const pose = center(state, { pitch: 0, roll: 20 * DEG });
    // the right of the camera (+x local) points down when the right side goes down
    const right = bodyToWorld(pose.orientation, new Vector3(1, 0, 0));
    expect(right.y).toBeLessThan(0);
  });

  it('follows the heading too', () => {
    const state = createQuadState();
    state.position.set(0, 3, 0);
    state.orientation = quatFromAxisAngle(Y, 90 * DEG);
    const pose = center(state, { pitch: 10 * DEG, roll: 0 });
    expect(pose.position.x).toBeCloseTo(0, 9);
    expect(pose.position.z).toBeGreaterThan(1);
  });
});

describe('the FPV camera with the mount', () => {
  it('the mount tilts the view up and moves the camera in the body axes', () => {
    const state = createQuadState();
    state.position.set(0, 5, 0);
    const base = targetPose('fpv', state);
    const tilted = targetPose('fpv', state, QUAD_CAMERAS, { pitch: 0, roll: 0 }, { pitch: 5 * DEG, roll: 0, lift: 0.02, fovAdd: 4 });
    const lookBase = bodyToWorld(base.orientation, new Vector3(0, 0, -1));
    const lookTilted = bodyToWorld(tilted.orientation, new Vector3(0, 0, -1));
    expect(Math.asin(lookTilted.y) - Math.asin(lookBase.y)).toBeCloseTo(5 * DEG, 6);
    expect(tilted.position.y - base.position.y).toBeCloseTo(0.02, 9);
    expect(tilted.fov).toBeCloseTo(base.fov + 4, 9);
  });

  it('the mount roll turns the horizon', () => {
    const state = createQuadState();
    const base = targetPose('fpv', state);
    const rolled = targetPose('fpv', state, QUAD_CAMERAS, { pitch: 0, roll: 0 }, { pitch: 0, roll: 5 * DEG, lift: 0, fovAdd: 0 });
    const rightBase = bodyToWorld(base.orientation, new Vector3(1, 0, 0));
    const rightRolled = bodyToWorld(rolled.orientation, new Vector3(1, 0, 0));
    expect(rightRolled.y).toBeLessThan(rightBase.y); // right side down
  });
});

describe('the rig', () => {
  function flyUp(effects: CameraEffects) {
    const rig = new CameraRig(QUAD_CAMERAS);
    rig.mode = 'fpv';
    rig.effects = effects;
    const state = createQuadState();
    state.position.set(0, 5, 0);
    rig.update(state, FRAME, { simDt: FRAME });
    let last = rig.update(state, FRAME, { simDt: FRAME });
    // a punch: forward velocity grows by 15 m/s2
    for (let i = 0; i < 30; i++) {
      state.velocity.x += 15 * FRAME;
      state.position.x += state.velocity.x * FRAME;
      last = rig.update(state, FRAME, { simDt: FRAME });
    }
    return last;
  }

  it('a punch forward tilts the FPV view up, with effects off it does not', () => {
    const base = flyUp('off');
    const normal = flyUp('normal');
    const lookY = (o: { orientation: import('three').Quaternion }) => bodyToWorld(o.orientation, new Vector3(0, 0, -1)).y;
    expect(lookY(normal)).toBeGreaterThan(lookY(base));
    expect(normal.fov).toBeGreaterThan(base.fov);
  });

  it('while paused (no simulated time) the camera does not invent accelerations', () => {
    const rig = new CameraRig(QUAD_CAMERAS);
    rig.mode = 'fpv';
    const state = createQuadState();
    rig.update(state, FRAME, { simDt: FRAME });
    state.velocity.x = 50; // a jump of the velocity while no time passed (a reset, an edit)
    const a = rig.update(state, FRAME, { simDt: 0 });
    const b = rig.update(state, FRAME, { simDt: 0 });
    expect(a.orientation.angleTo(b.orientation)).toBeLessThan(1e-9);
  });

  it('reset and a new mode clear the old swing', () => {
    const rig = new CameraRig(PLANE_CAMERAS);
    rig.mode = 'fpv';
    const state = createQuadState();
    rig.update(state, FRAME, { simDt: FRAME });
    state.velocity.x = 20;
    rig.update(state, FRAME, { simDt: FRAME });
    rig.reset();
    const still = createQuadState();
    const pose = rig.update(still, FRAME, { simDt: FRAME });
    expect(pose.orientation.angleTo(targetPose('fpv', still, PLANE_CAMERAS).orientation)).toBeLessThan(1e-9);
  });

  it('K cycles the effect levels', () => {
    const rig = new CameraRig();
    expect(rig.effects).toBe('normal');
    const seen: string[] = [];
    for (let i = 0; i < 4; i++) {
      rig.nextEffects();
      seen.push(rig.effects);
    }
    expect(seen).toEqual(['strong', 'off', 'subtle', 'normal']);
  });

  it('the chase camera swings with a diving vehicle after a moment (not at once)', () => {
    const rig = new CameraRig(QUAD_CAMERAS);
    const state = createQuadState();
    state.position.set(0, 5, 0);
    rig.update(state, FRAME, { simDt: FRAME });
    state.orientation = quatFromAxisAngle(Z, -30 * DEG); // nose down
    const first = rig.update(state, FRAME, { simDt: FRAME });
    let last = first;
    for (let i = 0; i < 60; i++) last = rig.update(state, FRAME, { simDt: FRAME });
    expect(last.position.y).toBeGreaterThan(first.position.y);
  });
});
