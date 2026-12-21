import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { PHYSICS_DT } from '../src/physics/constants';
import { WIND_PRESETS, Wind } from '../src/physics/wind';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const run = (sim: QuadSimulation, keys: string[], seconds: number) => {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
};
const bankAndPitch = (sim: QuadSimulation) => {
  const q = sim.state.orientation;
  const right = new Vector3(0, 0, 1).applyQuaternion(q);
  const nose = new Vector3(1, 0, 0).applyQuaternion(q);
  return { bank: (-Math.asin(right.y) * 180) / Math.PI, pitch: (Math.asin(nose.y) * 180) / Math.PI };
};
const tiltFromLevel = (sim: QuadSimulation) => {
  const up = new Vector3(0, 1, 0).applyQuaternion(sim.state.orientation);
  return (Math.acos(Math.min(Math.max(up.y, -1), 1)) * 180) / Math.PI;
};

function radioDrone(): QuadSimulation {
  QuadSimulation.radioControlsByDefault = true;
  try {
    const sim = new QuadSimulation();
    sim.mouseSensitivity = 1;
    return sim;
  } finally {
    QuadSimulation.radioControlsByDefault = false;
  }
}
function hovering(mode: 'Digit1' | 'Digit2' | 'Digit3' | 'Digit4'): QuadSimulation {
  const sim = radioDrone();
  run(sim, ['KeyW'], 2.2);
  run(sim, [], 2.5);
  sim.handleKey(mode);
  run(sim, [], 1);
  return sim;
}

describe('horizon mode', () => {
  it('levels itself when the sticks are centered, and acro does not', () => {
    const horizon = hovering('Digit3');
    run(horizon, ['ArrowRight'], 0.35); // a short tap: a tilt of some degrees
    run(horizon, [], 0.1);
    const tilted = tiltFromLevel(horizon);
    expect(tilted).toBeGreaterThan(5);
    run(horizon, [], 2.5);
    expect(tiltFromLevel(horizon)).toBeLessThan(2);
    const acro = hovering('Digit1');
    run(acro, ['ArrowRight'], 0.35);
    run(acro, [], 2.5);
    expect(tiltFromLevel(acro)).toBeGreaterThan(5); // acro stays where it is left
  });

  it('with a full stick it is pure acro: it can turn over', () => {
    const sim = hovering('Digit3');
    let most = 0;
    for (let i = 0; i < 2.5 / PHYSICS_DT; i++) {
      sim.step(new Set(['ArrowRight']), PHYSICS_DT);
      most = Math.max(most, tiltFromLevel(sim));
    }
    expect(most).toBeGreaterThan(120);
  });

  it('recovers from a dive and from a flip when the sticks are let go', () => {
    const sim = hovering('Digit3');
    let most = 0;
    for (let i = 0; i < 1.2 / PHYSICS_DT; i++) {
      sim.step(new Set(['ArrowUp']), PHYSICS_DT);
      most = Math.max(most, tiltFromLevel(sim));
    }
    expect(most).toBeGreaterThan(60);
    run(sim, [], 4);
    expect(tiltFromLevel(sim)).toBeLessThan(5);
  });

  it('keeps the throttle of acro and shows as horizon', () => {
    const sim = hovering('Digit3');
    expect(sim.modeLabel).toBe('HORIZON');
    expect(sim.preferredCamera).toBe('fpv');
    run(sim, ['KeyW'], 0.8);
    expect(sim.state.velocity.y).toBeGreaterThan(2);
  });

  it('with the mouse the stick is the mouse too: centered mouse levels', () => {
    const sim = hovering('Digit3');
    for (let i = 0; i < 100; i++) {
      sim.lookMove(4, 0);
      sim.step(new Set(), PHYSICS_DT);
    }
    run(sim, [], 6); // the mouse stick comes back slowly, then the drone levels
    expect(tiltFromLevel(sim)).toBeLessThan(2);
  });
});

describe('position hold', () => {
  it('brakes and holds the place when the sticks are let go', () => {
    const sim = hovering('Digit4');
    run(sim, ['ArrowUp'], 2.5);
    expect(sim.state.velocity.length()).toBeGreaterThan(3);
    run(sim, [], 4);
    expect(Math.hypot(sim.state.velocity.x, sim.state.velocity.z)).toBeLessThan(0.5);
    const place = sim.state.position.clone();
    run(sim, [], 8);
    expect(Math.hypot(sim.state.position.x - place.x, sim.state.position.z - place.z)).toBeLessThan(1);
    expect(sim.infoLines().join('\n')).toContain('holding the place');
    expect(sim.modeLabel).toBe('POS HOLD');
  });

  it('holds the place in a moderate wind, where angle mode is carried away', () => {
    const drift = (mode: 'Digit2' | 'Digit4') => {
      const sim = radioDrone();
      sim.setWind(new Wind(WIND_PRESETS[2] as (typeof WIND_PRESETS)[number], 5));
      run(sim, ['KeyW'], 2.2);
      run(sim, [], 2);
      sim.handleKey(mode);
      run(sim, [], 7);
      const place = sim.state.position.clone();
      run(sim, [], 12);
      return Math.hypot(sim.state.position.x - place.x, sim.state.position.z - place.z);
    };
    expect(drift('Digit4')).toBeLessThan(3);
    expect(drift('Digit2')).toBeGreaterThan(15);
  });

  it('after a push it holds the new place, [W]/[S] still climb and [A]/[D] still turn', () => {
    const sim = hovering('Digit4');
    run(sim, [], 3);
    const first = sim.state.position.clone();
    run(sim, ['ArrowRight'], 1.5);
    run(sim, [], 6);
    const second = sim.state.position.clone();
    expect(second.z - first.z).toBeGreaterThan(2);
    run(sim, [], 6);
    expect(Math.hypot(sim.state.position.x - second.x, sim.state.position.z - second.z)).toBeLessThan(1);
    const height = sim.state.position.y;
    run(sim, ['KeyW'], 1);
    expect(sim.state.position.y).toBeGreaterThan(height + 2);
    const nose = () => new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
    const before = Math.atan2(-nose().z, nose().x);
    run(sim, ['KeyA'], 0.8);
    expect(Math.atan2(-nose().z, nose().x) - before).toBeGreaterThan(0.5);
  });

  it('does not tilt the drone on the ground', () => {
    const sim = radioDrone();
    sim.handleKey('Digit4');
    run(sim, [], 3);
    const { bank, pitch } = bankAndPitch(sim);
    expect(Math.abs(bank)).toBeLessThan(1);
    expect(Math.abs(pitch)).toBeLessThan(1);
    expect(Math.hypot(sim.state.position.x, sim.state.position.z)).toBeLessThan(0.2);
  });
});

describe('[Q] the camera forward or down', () => {
  it('[Q] looks straight down, [Q] again goes back to the tilt that was set', () => {
    const sim = radioDrone();
    sim.handleKey('Period');
    const before = sim.cameras.fpvTilt;
    sim.handleKey('KeyQ');
    expect(sim.cameraDown).toBe(true);
    expect(sim.cameras.fpvTilt).toBeCloseTo(-Math.PI / 2, 5);
    sim.handleKey('Period'); // does nothing while it looks down
    expect(sim.cameras.fpvTilt).toBeCloseTo(-Math.PI / 2, 5);
    sim.handleKey('KeyQ');
    expect(sim.cameraDown).toBe(false);
    expect(sim.cameras.fpvTilt).toBeCloseTo(before, 5);
  });
});
