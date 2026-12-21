import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { LOOK_SENSITIVITY, LookControl, MAX_LOOK_PITCH, wrapAngle } from '../src/control/look';
import { PHYSICS_DT } from '../src/physics/constants';
import { createQuadState } from '../src/physics/quadcopter';
import { QUAD_CAMERAS, CameraRig, targetPose } from '../src/render/cameras';
import { quatFromAxisAngle } from '../src/physics/rotation';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;

function run(sim: QuadSimulation, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
}

function headingDeg(sim: QuadSimulation): number {
  const nose = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
  return (Math.atan2(-nose.z, nose.x) * 180) / Math.PI;
}

function airborne(): QuadSimulation {
  const sim = new QuadSimulation();
  sim.startHovering(14); // (a climb with the thrust lever, then letting go, leaves a climb speed: little air drag)
  run(sim, [], 2); // hovering
  return sim;
}

describe('look control (the aim)', () => {
  it('starts looking where the drone looks, level', () => {
    const look = new LookControl();
    look.sync(1.2);
    expect(look.aim.yaw).toBeCloseTo(1.2, 12);
    expect(look.aim.pitch).toBe(0);
  });

  it('mouse to the right turns the aim to the right (a negative yaw), mouse up looks up', () => {
    const look = new LookControl();
    look.turn(100, 0);
    expect(look.aim.yaw).toBeCloseTo(-100 * LOOK_SENSITIVITY, 12);
    look.turn(0, -100);
    expect(look.aim.pitch).toBeCloseTo(100 * LOOK_SENSITIVITY, 12);
    look.turn(0, 300);
    expect(look.aim.pitch).toBeLessThan(0);
  });

  it('the pitch stops at 85°, and the yaw goes around without a jump', () => {
    const look = new LookControl();
    look.turn(0, -100000);
    expect(look.aim.pitch).toBe(MAX_LOOK_PITCH);
    look.turn(0, 1e6);
    expect(look.aim.pitch).toBe(-MAX_LOOK_PITCH);
    const turning = new LookControl();
    for (let i = 0; i < 10; i++) turning.turn(-200, 0); // keeps turning left
    expect(Math.abs(turning.aim.yaw)).toBeLessThanOrEqual(Math.PI + 1e-9);
  });

  it('fine aim: the precision scale makes the mouse slower', () => {
    const a = new LookControl();
    const b = new LookControl();
    a.turn(100, 0, 1);
    b.turn(100, 0, 0.4);
    expect(b.aim.yaw).toBeCloseTo(a.aim.yaw * 0.4, 12);
  });

  it('wrapAngle keeps angles between -180° and 180°', () => {
    expect(wrapAngle(190 * DEG)).toBeCloseTo(-170 * DEG, 12);
    expect(wrapAngle(-190 * DEG)).toBeCloseTo(170 * DEG, 12);
    expect(wrapAngle(720 * DEG)).toBeCloseTo(0, 12);
  });

  it('the sticks: yaw toward the aim by the short way, forward only with the left button', () => {
    const look = new LookControl();
    look.aim = { yaw: 0.3, pitch: 0 };
    expect(look.sticks(0).yaw).toBeGreaterThan(0); // aim is to the left: turn left
    expect(look.sticks(0.3).yaw).toBeCloseTo(0, 12);
    expect(look.sticks(0.3 + 1).yaw).toBeLessThan(0);
    look.aim = { yaw: 170 * DEG, pitch: 0 };
    expect(look.sticks(-170 * DEG).yaw).toBeLessThan(0); // 20° away through the back: turn right, the short way
    expect(look.sticks(0).pitch).toBe(0);
    look.go = true;
    expect(look.sticks(0).pitch).toBeLessThan(0); // nose down = forward
    look.go = false;
    look.back = true;
    expect(look.sticks(0).pitch).toBeGreaterThan(0);
  });

  it('looking up while going gives a climb, looking down a descent, level gives none', () => {
    const look = new LookControl();
    look.go = true;
    look.aim = { yaw: 0, pitch: 40 * DEG };
    expect(look.sticks(0).throttle).toBe(1);
    look.aim = { yaw: 0, pitch: -20 * DEG };
    expect(look.sticks(0).throttle).toBeLessThan(0);
    expect(look.sticks(0).throttle).toBeGreaterThan(-1);
    look.aim = { yaw: 0, pitch: 0 };
    expect(look.sticks(0).throttle).toBe(0);
    look.go = false;
    look.aim = { yaw: 0, pitch: 40 * DEG };
    expect(look.sticks(0).throttle).toBe(0); // no button, no climb
  });
});

describe('the gimbal camera', () => {
  it('looks exactly where it is told, whatever the drone does', () => {
    const state = createQuadState();
    state.position.set(3, 5, 2);
    state.orientation.copy(quatFromAxisAngle(new Vector3(1, 0, 0), 0.5)); // rolled 29°
    const aim = { yaw: 40 * DEG, pitch: 20 * DEG };
    const pose = targetPose('fpv', state, QUAD_CAMERAS, undefined, undefined, aim);
    const look = new Vector3(0, 0, -1).applyQuaternion(pose.orientation);
    const expected = new Vector3(Math.cos(aim.pitch) * Math.cos(aim.yaw), Math.sin(aim.pitch), -Math.cos(aim.pitch) * Math.sin(aim.yaw));
    expect(look.distanceTo(expected)).toBeLessThan(1e-9);
    // the horizon stays level: the camera's right axis is horizontal
    const right = new Vector3(1, 0, 0).applyQuaternion(pose.orientation);
    expect(Math.abs(right.y)).toBeLessThan(1e-9);
  });

  it('without a gimbal the camera is the same as before (fixed to the frame, tilted up)', () => {
    const state = createQuadState();
    const pose = targetPose('fpv', state, QUAD_CAMERAS);
    const look = new Vector3(0, 0, -1).applyQuaternion(pose.orientation);
    expect(Math.asin(look.y)).toBeCloseTo(QUAD_CAMERAS.fpvTilt, 9);
  });

  it('the rig passes the gimbal to the FPV camera', () => {
    const rig = new CameraRig();
    rig.setMode('fpv');
    const pose = rig.update(createQuadState(), 1 / 60, { gimbal: { yaw: Math.PI / 2, pitch: 0 } });
    const look = new Vector3(0, 0, -1).applyQuaternion(pose.orientation);
    expect(look.z).toBeLessThan(-0.99); // yaw 90° to the left = looking along -z
  });
});

describe('mouse look in the simulation', () => {
  it('[L] turns it on (and the FPV camera is the one that goes with it) and off again', () => {
    const sim = new QuadSimulation();
    expect(sim.lookActive).toBe(false);
    expect(sim.preferredCamera).toBeUndefined();
    sim.handleKey('KeyL');
    expect(sim.lookActive).toBe(true);
    expect(sim.preferredCamera).toBe('fpv');
    expect(sim.modeLabel).toBe('LOOK');
    expect(sim.title).toContain('mouse look');
    sim.handleKey('KeyL');
    expect(sim.lookActive).toBe(false);
  });

  it('[M] keeps the mouse: in acro it turns the drone itself, and the gimbal camera is off', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    expect(sim.lookAim).toBeDefined();
    sim.handleKey('KeyM');
    expect(sim.lookActive).toBe(true); // the mouse still works
    expect(sim.modeLabel).toBe('ACRO MOUSE');
    expect(sim.title).toContain('with the mouse');
    expect(sim.lookAim).toBeUndefined(); // the camera is fixed to the drone in acro
    sim.handleKey('KeyM');
    expect(sim.lookActive).toBe(true);
    expect(sim.modeLabel).toBe('LOOK');
    expect(sim.lookAim).toBeDefined();
  });

  it('[L] in acro turns the mouse on without leaving acro', () => {
    const sim = airborne();
    sim.handleKey('KeyM');
    sim.handleKey('KeyL');
    expect(sim.modeLabel).toBe('ACRO MOUSE');
    sim.handleKey('KeyL');
    expect(sim.modeLabel).toBe('ACRO');
  });

  it('coming back from acro, the aim starts where the drone looks', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.handleKey('KeyM');
    sim.lookMove(-(80 * DEG) / LOOK_SENSITIVITY, 0); // the mouse turns the drone 80° to the left
    run(sim, [], 1.5);
    const heading = headingDeg(sim);
    expect(heading).toBeGreaterThan(70);
    sim.handleKey('KeyM');
    expect(sim.lookAim?.yaw).toBeCloseTo((heading * DEG), 1);
  });

  it('the drone turns its nose to where the mouse points', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.lookMove(-(90 * DEG) / LOOK_SENSITIVITY, 0); // 90° to the left
    run(sim, [], 4);
    expect(headingDeg(sim)).toBeGreaterThan(85);
    expect(headingDeg(sim)).toBeLessThan(95);
    // and it stays level and at the same height
    const up = new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation);
    expect(up.y).toBeGreaterThan(0.999);
  });

  it('it takes the short way: 170° to the right and then 40° more is a turn of 40°, not 320°', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.lookMove((170 * DEG) / LOOK_SENSITIVITY, 0);
    run(sim, [], 5);
    expect(headingDeg(sim)).toBeLessThan(-165);
    sim.lookMove((40 * DEG) / LOOK_SENSITIVITY, 0);
    let maxRate = 0;
    for (let i = 0; i < 500 * 3; i++) {
      sim.step(new Set(), PHYSICS_DT);
      maxRate = Math.max(maxRate, Math.abs(sim.state.omega.y));
    }
    expect(maxRate).toBeLessThan(2.6); // never faster than the yaw of the angle mode
    expect(Math.abs(headingDeg(sim)) > 170 || headingDeg(sim) > 150).toBe(true); // around 150° (= -210°)
  });

  it('left button: it flies toward the aim; no button, it hovers', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.lookMove(-(90 * DEG) / LOOK_SENSITIVITY, 0); // aim 90° to the left: along -z
    run(sim, [], 3);
    const start = sim.state.position.clone();
    run(sim, [], 1);
    expect(sim.state.position.distanceTo(start)).toBeLessThan(0.3); // hovering
    sim.setLookButtons(true, false);
    run(sim, [], 3);
    const moved = sim.state.position.clone().sub(start);
    expect(-moved.z).toBeGreaterThan(3); // toward -z: where the camera looks
    expect(Math.abs(moved.x)).toBeLessThan(Math.abs(moved.z) * 0.3);
    sim.setLookButtons(false, false);
    run(sim, [], 6);
    expect(sim.state.velocity.length()).toBeLessThan(1); // (it brakes and the last part is slow)
  });

  it('looking up while going: it climbs. Looking down: it descends.', () => {
    const up = airborne();
    up.handleKey('KeyL');
    up.lookMove(0, -(30 * DEG) / LOOK_SENSITIVITY);
    const y0 = up.state.position.y;
    up.setLookButtons(true, false);
    run(up, [], 2.5);
    expect(up.state.position.y).toBeGreaterThan(y0 + 2);

    const down = airborne();
    down.handleKey('KeyL');
    down.lookMove(0, (30 * DEG) / LOOK_SENSITIVITY);
    const z0 = down.state.position.y;
    down.setLookButtons(true, false);
    run(down, [], 2);
    expect(down.state.position.y).toBeLessThan(z0 - 1);
  });

  it('right button flies backward', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.setLookButtons(false, true);
    run(sim, [], 2.5);
    expect(sim.state.position.x).toBeLessThan(-0.5);
  });

  it('[A] and [D] turn the aim (and so the drone)', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    run(sim, ['KeyA'], 0.5);
    run(sim, [], 3);
    expect(headingDeg(sim)).toBeGreaterThan(30);
  });

  it('the mouse and the buttons do nothing when mouse look is off', () => {
    const sim = airborne();
    sim.lookMove(500, 0);
    sim.setLookButtons(true, false);
    run(sim, [], 2);
    expect(sim.state.position.length()).toBeLessThan(15);
    expect(Math.abs(headingDeg(sim))).toBeLessThan(1);
    expect(sim.lookAim).toBeUndefined();
  });

  it('a reset starts looking ahead again, with the mouse look still on', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.lookMove(300, -100);
    sim.reset();
    expect(sim.lookActive).toBe(true);
    expect(sim.lookAim?.yaw).toBeCloseTo(0, 12);
    expect(sim.lookAim?.pitch).toBeCloseTo(0, 12);
  });

  it('the panel shows where the mouse points and what the buttons do', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyL');
    sim.lookMove(-(30 * DEG) / LOOK_SENSITIVITY, -(10 * DEG) / LOOK_SENSITIVITY);
    sim.setLookButtons(true, false);
    const text = sim.infoLines().join('\n');
    expect(text).toMatch(/Mouse look: 30° left, 10° up  GOING/);
    expect(sim.help.join('\n')).toContain('[Left button] fly toward the aim');
  });
});

describe('the mouse in acro', () => {
  function acroWithMouse(): QuadSimulation {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.handleKey('KeyM');
    run(sim, [], 0.3);
    return sim;
  }
  const pitchDeg = (sim: QuadSimulation) => (Math.asin(new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation).y) * 180) / Math.PI;

  it('mouse to the left turns the drone to the left, about as many degrees as the mouse moved', () => {
    const sim = acroWithMouse();
    const before = headingDeg(sim);
    sim.lookMove(-(60 * DEG) / LOOK_SENSITIVITY, 0);
    run(sim, [], 1);
    const turned = headingDeg(sim) - before;
    expect(turned).toBeGreaterThan(50);
    expect(turned).toBeLessThan(70);
  });

  it('mouse to the right turns it to the right; moving the mouse up pitches the nose up', () => {
    const right = acroWithMouse();
    right.lookMove((40 * DEG) / LOOK_SENSITIVITY, 0);
    run(right, [], 1);
    expect(headingDeg(right)).toBeLessThan(-30);
    const up = acroWithMouse();
    up.lookMove(0, -(30 * DEG) / LOOK_SENSITIVITY);
    run(up, [], 1);
    expect(pitchDeg(up)).toBeGreaterThan(22);
    const down = acroWithMouse();
    down.lookMove(0, (30 * DEG) / LOOK_SENSITIVITY);
    run(down, [], 1);
    expect(pitchDeg(down)).toBeLessThan(-22);
  });

  it('the drone stays where the mouse left it (acro does not level itself)', () => {
    const sim = acroWithMouse();
    sim.lookMove(0, -(40 * DEG) / LOOK_SENSITIVITY);
    run(sim, [], 1);
    const after = pitchDeg(sim);
    run(sim, [], 1);
    expect(Math.abs(pitchDeg(sim) - after)).toBeLessThan(3);
  });

  it('a flick is limited to the turning speed of the rates', () => {
    const sim = acroWithMouse();
    sim.lookMove(-(3000 * DEG) / LOOK_SENSITIVITY, 0); // an enormous flick
    let fastest = 0;
    for (let i = 0; i < 500 * 2; i++) {
      sim.step(new Set(), PHYSICS_DT);
      fastest = Math.max(fastest, Math.abs(sim.state.omega.y));
    }
    expect(fastest).toBeLessThan(13); // the freestyle rates: 700 °/s = 12.2 rad/s
    expect(fastest).toBeGreaterThan(8);
  });

  it('the left button is full throttle, like Shift', () => {
    const sim = acroWithMouse();
    run(sim, [], 0.5);
    const hover = sim.thrustG;
    sim.setLookButtons(true, false);
    run(sim, [], 0.5);
    expect(sim.thrustG).toBeGreaterThan(hover + 2);
    sim.setLookButtons(false, false);
    run(sim, [], 0.5);
    expect(sim.thrustG).toBeLessThan(hover + 0.5);
  });

  it('the sticks still work together with the mouse', () => {
    const sim = acroWithMouse();
    sim.lookMove(0, -(20 * DEG) / LOOK_SENSITIVITY);
    run(sim, ['ArrowRight'], 0.3); // a bit of roll
    run(sim, [], 0.5);
    const up = new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation);
    expect(up.y).toBeLessThan(0.99); // it is not level any more
  });
});

describe('speed with the mouse look', () => {
  it('going straight: it gets to 35 km/h or more, and it holds its height', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    const y0 = sim.state.position.y;
    sim.setLookButtons(true, false);
    run(sim, [], 6);
    const speed = sim.state.velocity.length();
    expect(speed * 3.6).toBeGreaterThan(35);
    expect(Math.abs(sim.state.position.y - y0)).toBeLessThan(2.5);
  });

  it('with Shift (boost) it is faster still, and it does not fall', () => {
    const slow = airborne();
    slow.handleKey('KeyL');
    slow.setLookButtons(true, false);
    run(slow, [], 6);
    const fast = airborne();
    fast.handleKey('KeyL');
    const y0 = fast.state.position.y;
    fast.setLookButtons(true, false);
    run(fast, ['ShiftLeft'], 6);
    expect(fast.state.velocity.length()).toBeGreaterThan(slow.state.velocity.length() + 1.5);
    expect(fast.state.position.y).toBeGreaterThan(y0 - 4);
  });

  it('after the run it stops again and levels out', () => {
    const sim = airborne();
    sim.handleKey('KeyL');
    sim.setLookButtons(true, false);
    run(sim, [], 4);
    sim.setLookButtons(false, false);
    run(sim, [], 6);
    expect(sim.state.velocity.length()).toBeLessThan(1);
    expect(new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation).y).toBeGreaterThan(0.995);
  });

  it('the normal angle mode keeps its 30° (nothing changed without the mouse)', () => {
    const sim = airborne();
    run(sim, ['ArrowUp'], 3);
    const tilt = Math.acos(new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation).y) * 180 / Math.PI;
    expect(tilt).toBeLessThan(31);
  });
});
