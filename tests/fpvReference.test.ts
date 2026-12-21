import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { PHYSICS_DT } from '../src/physics/constants';
import { QUAD_CAMERAS } from '../src/render/cameras';
import { fpvLook } from '../src/render/fpvEffects';
import { osdCameraText } from '../src/render/osd';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;
const run = (sim: QuadSimulation, keys: string[], seconds: number) => {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
};

describe('the tilt of the FPV camera', () => {
  it('[.] tilts it up and [,] down, 5° each, from -45° to 70°', () => {
    const sim = new QuadSimulation();
    expect(sim.cameras.fpvTilt).toBeCloseTo(25 * DEG, 9);
    sim.handleKey('Period');
    expect(sim.cameras.fpvTilt).toBeCloseTo(30 * DEG, 9);
    for (let i = 0; i < 20; i++) sim.handleKey('Period');
    expect(sim.cameras.fpvTilt).toBeCloseTo(70 * DEG, 9);
    for (let i = 0; i < 30; i++) sim.handleKey('Comma');
    expect(sim.cameras.fpvTilt).toBeCloseTo(-45 * DEG, 9);
  });

  it('each drone has its own camera: the shared default is never changed', () => {
    const sim = new QuadSimulation();
    sim.handleKey('Period');
    expect(QUAD_CAMERAS.fpvTilt).toBeCloseTo(25 * DEG, 9);
    expect(new QuadSimulation().cameras.fpvTilt).toBeCloseTo(25 * DEG, 9);
  });

  it('the line of the OSD at the left reads like the goggles: FOV and TILT', () => {
    expect(osdCameraText(130.2, 45)).toBe('FOV:130°\nTILT:45°');
  });
});

describe('the sticks drawn on the OSD', () => {
  it('rest in the middle in angle mode', () => {
    const sim = new QuadSimulation();
    run(sim, [], 0.5);
    expect(sim.stickDisplay).toEqual({ leftX: -0, leftY: 0, rightX: 0, rightY: -0 });
  });

  it('follow the keys: forward is up on the right stick, a bank to the right is right, yaw right is right', () => {
    const sim = new QuadSimulation();
    run(sim, ['ArrowUp', 'ArrowRight', 'KeyD', 'KeyW'], 0.6);
    const sticks = sim.stickDisplay;
    expect(sticks.rightY).toBeGreaterThan(0.5);
    expect(sticks.rightX).toBeGreaterThan(0.5);
    expect(sticks.leftX).toBeGreaterThan(0.5);
    expect(sticks.leftY).toBeGreaterThan(0.5);
  });

  it('in acro the left stick is the throttle lever: down at the start, up with Shift', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyM');
    run(sim, [], 0.2);
    expect(sim.stickDisplay.leftY).toBe(-1);
    run(sim, ['ShiftLeft'], 0.2);
    expect(sim.stickDisplay.leftY).toBe(1);
  });

  it('in acro the mouse moves the sticks too', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyL');
    sim.handleKey('KeyM');
    run(sim, [], 0.1);
    sim.lookMove(-300, 0); // to the left: the drone turns left, the yaw stick goes left
    run(sim, [], 0.05);
    expect(sim.stickDisplay.leftX).toBeLessThan(-0.2);
  });
});

describe('what the FPV camera sees of its own drone', () => {
  it('only the front arms, motors, propellers and LEDs are drawn (and all again in the other views)', () => {
    const sim = new QuadSimulation();
    sim.setFpvView(true);
    const hidden = sim.model.children.filter((child) => !child.visible);
    const shown = sim.model.children.filter((child) => child.visible);
    expect(shown.length).toBe(2 * 4); // two arms: arm, motor, propeller, LED strip each
    expect(hidden.length).toBeGreaterThan(0);
    sim.setFpvView(false);
    expect(sim.model.children.every((child) => child.visible)).toBe(true);
  });
});

describe('the lens', () => {
  const still = { omega: new Vector3(), velocity: new Vector3() };
  it('is soft at the edges only when the effects are on', () => {
    expect(fpvLook(still, 25 * DEG, 105, 'normal').softness).toBeGreaterThan(0);
    expect(fpvLook(still, 25 * DEG, 105, 'off').softness).toBe(0);
    expect(fpvLook(still, 25 * DEG, 105, 'strong').softness).toBeGreaterThan(fpvLook(still, 25 * DEG, 105, 'normal').softness);
  });
});

describe('the mouse on the picture of the sticks', () => {
  it('rateToStick undoes stickToRate', async () => {
    const { RATE_PROFILES, rateToStick, stickToRate } = await import('../src/control/rates');
    const axis = RATE_PROFILES[1]!.pitch;
    for (const stick of [-1, -0.6, -0.1, 0, 0.3, 0.8, 1]) {
      expect(rateToStick(axis, stickToRate(axis, stick))).toBeCloseTo(stick, 6);
    }
    expect(rateToStick(axis, 10 * axis.max)).toBe(1);
  });

  it('a moderate mouse movement moves the dot a clear way, not a hair', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyL');
    sim.handleKey('KeyM');
    run(sim, [], 0.1);
    sim.lookMove(0, -(30 * DEG) / 0.0022); // 30° of pitch with the mouse
    run(sim, [], 0.05);
    expect(Math.abs(sim.stickDisplay.rightY)).toBeGreaterThan(0.3);
  });
});

describe('banking into the turn with the mouse in acro', () => {
  const rollDeg = (sim: QuadSimulation) => {
    // the right side of the drone (+z) seen from the world: it goes down when it banks to the right
    const right = new Vector3(0, 0, 1).applyQuaternion(sim.state.orientation);
    return -Math.asin(Math.min(Math.max(right.y, -1), 1)) / DEG;
  };
  function acroMouse(): QuadSimulation {
    const sim = new QuadSimulation();
    run(sim, ['KeyW'], 2.5);
    run(sim, ['KeyS'], 0.6);
    run(sim, [], 2);
    sim.handleKey('KeyL');
    sim.handleKey('KeyM');
    run(sim, [], 0.3);
    return sim;
  }

  it('a turn to the left banks to the left, and the bank goes away when the mouse stops', () => {
    const sim = acroMouse();
    sim.lookMove(-(90 * DEG) / 0.0022, 0);
    let mostBank = 0;
    let sticksRight = 0;
    for (let i = 0; i < 500; i++) {
      sim.step(new Set(), PHYSICS_DT);
      mostBank = Math.min(mostBank, rollDeg(sim)); // negative = left
      sticksRight = Math.min(sticksRight, sim.stickDisplay.rightX);
    }
    expect(mostBank).toBeLessThan(-6);
    expect(sticksRight).toBeLessThan(-0.15); // the dot of the right stick goes left
    run(sim, [], 2.5);
    expect(Math.abs(rollDeg(sim))).toBeLessThan(4);
  });

  it('a turn to the right banks to the right (the dot goes right)', () => {
    const sim = acroMouse();
    sim.lookMove((90 * DEG) / 0.0022, 0);
    let mostRight = 0;
    let dot = 0;
    for (let i = 0; i < 500; i++) {
      sim.step(new Set(), PHYSICS_DT);
      mostRight = Math.max(mostRight, rollDeg(sim));
      dot = Math.max(dot, sim.stickDisplay.rightX);
    }
    expect(mostRight).toBeGreaterThan(6);
    expect(dot).toBeGreaterThan(0.15);
  });

  it('it does not change how far the drone turns', () => {
    const sim = acroMouse();
    const nose = () => {
      const n = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
      return (Math.atan2(-n.z, n.x) * 180) / Math.PI;
    };
    const before = nose();
    sim.lookMove(-(60 * DEG) / 0.0022, 0);
    run(sim, [], 1.5);
    expect(nose() - before).toBeGreaterThan(45);
    expect(nose() - before).toBeLessThan(75);
  });
});
