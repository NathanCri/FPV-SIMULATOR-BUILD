import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { LOOK_SENSITIVITY } from '../src/control/look';
import { sticksFromGameKeys } from '../src/control/pilot';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;
const run = (sim: QuadSimulation, keys: string[], seconds: number) => {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
};
const heading = (sim: QuadSimulation) => {
  const nose = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
  return (Math.atan2(-nose.z, nose.x) * 180) / Math.PI;
};

// A drone with the game keys, hovering at about 10 m
function gameDrone(): QuadSimulation {
  const sim = new QuadSimulation();
  sim.handleKey('KeyJ');
  run(sim, ['Space'], 2.5);
  run(sim, ['ControlLeft'], 0.6);
  run(sim, [], 2.5);
  return sim;
}

describe('the keys of the game pattern', () => {
  it('[W] forward, [S] back, [A] left, [D] right, [Space] up, [Ctrl] down; no yaw', () => {
    expect(sticksFromGameKeys(new Set(['KeyW']))).toEqual({ throttle: 0, roll: 0, pitch: -1, yaw: 0 });
    expect(sticksFromGameKeys(new Set(['KeyS']))).toEqual({ throttle: 0, roll: 0, pitch: 1, yaw: 0 });
    expect(sticksFromGameKeys(new Set(['KeyA'])).roll).toBe(-1);
    expect(sticksFromGameKeys(new Set(['KeyD'])).roll).toBe(1);
    expect(sticksFromGameKeys(new Set(['Space'])).throttle).toBe(1);
    expect(sticksFromGameKeys(new Set(['ControlLeft'])).throttle).toBe(-1);
    expect(sticksFromGameKeys(new Set(['ControlRight'])).throttle).toBe(-1);
    expect(sticksFromGameKeys(new Set(['KeyZ'])).throttle).toBe(-1);
    expect(sticksFromGameKeys(new Set(['Space', 'KeyZ'])).throttle).toBe(0);
    expect(sticksFromGameKeys(new Set(['ArrowLeft'])).yaw).toBe(1); // + turns left
    expect(sticksFromGameKeys(new Set(['ArrowRight'])).yaw).toBe(-1);
  });
});

describe('flying with the game keys', () => {
  it('[Space] climbs and [Ctrl] / [Z] descend', () => {
    const sim = gameDrone();
    const y0 = sim.state.position.y;
    run(sim, ['Space'], 1.5);
    expect(sim.state.position.y).toBeGreaterThan(y0 + 1);
    const up = sim.state.position.y;
    run(sim, ['ControlLeft'], 3.5); // it was still going up: it first has to stop
    expect(sim.state.position.y).toBeLessThan(up - 1);
    expect(sim.state.velocity.y).toBeLessThan(-1);
    const down = sim.state.position.y;
    run(sim, ['KeyZ'], 1.5);
    expect(sim.state.position.y).toBeLessThan(down - 1);
  });

  it('[W] goes forward and [S] back, along the nose, without turning', () => {
    const sim = gameDrone();
    const h0 = heading(sim);
    run(sim, ['KeyW'], 1.5);
    expect(sim.state.velocity.x).toBeGreaterThan(3);
    run(sim, ['KeyS'], 3);
    expect(sim.state.velocity.x).toBeLessThan(-1);
    expect(Math.abs(heading(sim) - h0)).toBeLessThan(2);
  });

  it('[A] and [D] slide sideways and the nose keeps pointing the same way', () => {
    const sim = gameDrone();
    const h0 = heading(sim);
    run(sim, ['KeyD'], 1.5);
    expect(sim.state.velocity.z).toBeGreaterThan(3); // the right side of the drone is +z
    run(sim, ['KeyA'], 3);
    expect(sim.state.velocity.z).toBeLessThan(-1);
    expect(Math.abs(heading(sim) - h0)).toBeLessThan(2);
  });

  it('the arrows left / right turn the drone, and [W] then goes where it points now', () => {
    const sim = gameDrone();
    run(sim, ['ArrowLeft'], 1.2);
    const turned = heading(sim);
    expect(turned).toBeGreaterThan(30);
    run(sim, [], 1);
    const h = heading(sim) * DEG;
    run(sim, ['KeyW'], 1.5);
    const velocity = sim.state.velocity;
    const along = velocity.x * Math.cos(h) - velocity.z * Math.sin(h);
    const across = velocity.x * Math.sin(h) + velocity.z * Math.cos(h);
    expect(along).toBeGreaterThan(3);
    expect(Math.abs(across)).toBeLessThan(1);
  });

  it('the arrows up / down tilt the camera on the frame (without the mouse)', () => {
    const sim = gameDrone();
    const t0 = sim.cameras.fpvTilt;
    run(sim, ['ArrowUp'], 0.5);
    expect(sim.cameras.fpvTilt).toBeGreaterThan(t0 + 10 * DEG);
    run(sim, ['ArrowDown'], 3);
    expect(sim.cameras.fpvTilt).toBeCloseTo(-45 * DEG, 6);
    run(sim, ['ArrowUp'], 5);
    expect(sim.cameras.fpvTilt).toBeCloseTo(70 * DEG, 6);
  });

  it('the camera does not change where the drone goes: looking down while flying forward keeps the height', () => {
    const sim = gameDrone();
    run(sim, ['ArrowDown'], 1); // the camera looks down
    const y0 = sim.state.position.y;
    run(sim, ['KeyW'], 3);
    expect(Math.abs(sim.state.position.y - y0)).toBeLessThan(1);
    expect(sim.state.velocity.x).toBeGreaterThan(3);
  });
});

describe('the game keys with the mouse', () => {
  function withMouse(): QuadSimulation {
    const sim = gameDrone();
    sim.handleKey('KeyL');
    run(sim, [], 0.3);
    return sim;
  }

  it('the mouse turns the drone (the camera) and [W] goes where the camera looks', () => {
    const sim = withMouse();
    sim.lookMove(-(70 * DEG) / LOOK_SENSITIVITY, 0);
    run(sim, [], 2);
    const h = heading(sim);
    expect(h).toBeGreaterThan(55);
    run(sim, ['KeyW'], 1.5);
    const rad = h * DEG;
    const along = sim.state.velocity.x * Math.cos(rad) - sim.state.velocity.z * Math.sin(rad);
    expect(along).toBeGreaterThan(3);
  });

  it('the mouse up / down tilts the camera and never moves the drone up or down', () => {
    const sim = withMouse();
    sim.lookMove(0, (35 * DEG) / LOOK_SENSITIVITY); // down
    run(sim, [], 0.2);
    expect((sim.lookAim?.pitch ?? 0) / DEG).toBeCloseTo(-35, 0);
    const y0 = sim.state.position.y;
    run(sim, ['KeyW'], 3);
    expect(Math.abs(sim.state.position.y - y0)).toBeLessThan(1);
  });

  it('[Space] and [Ctrl] still climb and descend with the mouse on, and [A]/[D] slide', () => {
    const sim = withMouse();
    const y0 = sim.state.position.y;
    run(sim, ['Space'], 1.5);
    expect(sim.state.position.y).toBeGreaterThan(y0 + 1);
    const h0 = heading(sim);
    run(sim, ['KeyD'], 1.5);
    expect(sim.state.velocity.z).toBeGreaterThan(2);
    expect(Math.abs(heading(sim) - h0)).toBeLessThan(3);
  });

  it('the arrows also turn and tilt the aim', () => {
    const sim = withMouse();
    run(sim, ['ArrowUp'], 0.5);
    expect((sim.lookAim?.pitch ?? 0) / DEG).toBeGreaterThan(10);
    run(sim, ['ArrowLeft'], 0.5);
    expect((sim.lookAim?.yaw ?? 0) / DEG).toBeGreaterThan(20);
  });
});

describe('switching the keys', () => {
  it('[J] twice ends on the radio keys, where [W] climbs', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyJ');
    sim.handleKey('KeyJ');
    run(sim, ['KeyW'], 2);
    expect(sim.state.position.y).toBeGreaterThan(1);
  });

  it('the default stays classic (main turns the game keys on)', () => {
    expect(QuadSimulation.gameControlsByDefault).toBe(false);
    const sim = new QuadSimulation();
    run(sim, ['Space'], 1);
    expect(sim.state.position.y).toBeLessThan(0.1);
  });

  it('the game keys do not change acro (the lever keys are the same)', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyJ');
    sim.handleKey('KeyM');
    run(sim, ['KeyW'], 1);
    expect(sim.stickDisplay.leftY).toBeGreaterThan(-1); // [W] raised the lever
  });
});

describe('[Space] and [Ctrl] ask for a climb speed and the height is held', () => {
  it('[Space] climbs at about 5 m/s and [Ctrl] sinks at about 4 m/s', () => {
    const sim = gameDrone();
    run(sim, ['Space'], 2);
    expect(sim.state.velocity.y).toBeGreaterThan(4);
    expect(sim.state.velocity.y).toBeLessThan(6);
    run(sim, ['ControlLeft'], 3);
    expect(sim.state.velocity.y).toBeLessThan(-3);
    expect(sim.state.velocity.y).toBeGreaterThan(-5.6); // (a little over 4: with less air drag the speed overshoots a bit)
  });

  it('with no key the height is held: it stops going up at once, it does not drift', () => {
    const sim = gameDrone();
    run(sim, ['Space'], 1.5);
    run(sim, [], 1.5); // it brakes
    const y = sim.state.position.y;
    run(sim, [], 4);
    expect(Math.abs(sim.state.velocity.y)).toBeLessThan(0.2);
    expect(Math.abs(sim.state.position.y - y)).toBeLessThan(0.5);
  });

  it('the power follows: more with [Space], less with [Ctrl], the hover value with nothing', () => {
    const sim = gameDrone();
    const throttle = () => sim.motorSpeeds.reduce((sum, speed) => sum + speed, 0) / sim.motorSpeeds.length / sim.maxMotorSpeed;
    run(sim, [], 1);
    const hover = throttle();
    run(sim, ['Space'], 0.3);
    expect(throttle()).toBeGreaterThan(hover + 0.05);
    run(sim, [], 3);
    run(sim, ['ControlLeft'], 0.3);
    expect(throttle()).toBeLessThan(hover - 0.05);
  });

  it('[W] / [S] / [A] / [D] never change the height (no climbing, no sinking)', () => {
    for (const key of ['KeyW', 'KeyS', 'KeyA', 'KeyD']) {
      const sim = gameDrone();
      run(sim, [], 2);
      const y0 = sim.state.position.y;
      let most = 0;
      const pressed = new Set([key]);
      for (let i = 0; i < Math.round(4 / PHYSICS_DT); i++) {
        sim.step(pressed, PHYSICS_DT);
        most = Math.max(most, Math.abs(sim.state.position.y - y0));
      }
      expect(most, key).toBeLessThan(0.5);
    }
  });

  it('it does not sink into the ground or crash when [Ctrl] is held all the way down', () => {
    const sim = gameDrone();
    run(sim, ['ControlLeft'], 8);
    expect(sim.state.position.y).toBeLessThan(0.2);
    expect(sim.takeImpact()).toBeLessThan(1.5); // it lands softly
  });
});

describe('[Space] and [Ctrl] in acro (the lever of the throttle)', () => {
  const lever = (sim: QuadSimulation) => (sim.stickDisplay.leftY + 1) / 2;
  it('[Space] pushes the lever up and [Ctrl] / [Z] pull it down, with or without the mouse', () => {
    for (const mouse of [false, true]) {
      const sim = new QuadSimulation();
      sim.handleKey('KeyJ');
      if (mouse) sim.handleKey('KeyL');
      sim.handleKey('KeyM');
      run(sim, [], 0.2);
      expect(lever(sim)).toBe(0);
      run(sim, ['Space'], 2);
      expect(lever(sim)).toBeGreaterThan(0.5);
      const up = lever(sim);
      run(sim, ['ControlLeft'], 1);
      expect(lever(sim)).toBeLessThan(up - 0.2);
      const down = lever(sim);
      run(sim, ['KeyZ'], 0.5);
      expect(lever(sim)).toBeLessThan(down - 0.05);
    }
  });

  it('[Space] makes the drone lift off in acro, and [W] / [S] still work', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyM');
    run(sim, ['Space'], 3);
    expect(sim.state.position.y).toBeGreaterThan(1);
    const other = new QuadSimulation();
    other.handleKey('KeyM');
    run(other, ['KeyW'], 3);
    expect(other.state.position.y).toBeGreaterThan(1);
  });
});
