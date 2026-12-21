import { describe, expect, it } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { loadRacingQuad } from '../src/drones/library';
import { quadParamsFromDrone } from '../src/parts/build';
import { createQuadState, hoverSpeed, stepQuad } from '../src/physics/quadcopter';
import { DEFAULT_PROPELLER_PITCH, inflowGain } from '../src/physics/propellerInflow';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

// Goals taken from real quads and from the reference game video (see CONVENTIONS.md, "Real targets"), not from what the
// code did before: a physics that passes its own tests but does not look like a drone is the failure that these catch.
const params = quadParamsFromDrone(loadRacingQuad());
const MAX_SPEED = 3000; // rad/s, the motor limit

describe('real targets of the 5 inch racing quad', () => {
  it('a free fall reaches about 22 m/s (80 km/h), not 8 m/s', () => {
    let state = createQuadState();
    state.position.y = 2000;
    for (let i = 0; i < 40 / PHYSICS_DT; i++) state = stepQuad(params, state, [0, 0, 0, 0], PHYSICS_DT);
    const fall = -state.velocity.y;
    expect(fall).toBeGreaterThan(20);
    expect(fall).toBeLessThan(26);
  });

  it('the propellers push less when the air goes through them: at least 30% less at 30 m/s along the axis', () => {
    expect(inflowGain(0, 2000, DEFAULT_PROPELLER_PITCH)).toBeCloseTo(1, 6);
    expect(inflowGain(30, 2000, DEFAULT_PROPELLER_PITCH)).toBeLessThan(0.7);
    expect(inflowGain(-5, 2000, DEFAULT_PROPELLER_PITCH)).toBeGreaterThan(1); // falling through the air: a little more
  });

  it('the top speed in level flight is about 28 to 45 m/s (100 to 160 km/h)', () => {
    // Full motors, the nose held at a steady tilt that balances the weight (found by trying tilts): speed settles
    let best = 0;
    for (const tiltDeg of [60, 66, 72, 76]) {
      let state = createQuadState();
      state.position.y = 100;
      const tilt = (tiltDeg * Math.PI) / 180;
      state.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), -tilt); // nose down: thrust forward
      const speeds = new Array<number>(4).fill(MAX_SPEED);
      for (let i = 0; i < 25 / PHYSICS_DT; i++) {
        state = stepQuad(params, state, speeds, PHYSICS_DT);
        state.omega.set(0, 0, 0); // held (what the controller does)
        if (state.position.y < 20) break;
      }
      if (state.position.y > 20) best = Math.max(best, Math.hypot(state.velocity.x, state.velocity.z));
    }
    expect(best).toBeGreaterThan(28);
    expect(best).toBeLessThan(45);
  });

  it('the hover is where the weight is carried: the motors at about a third of their top speed', () => {
    const ratio = hoverSpeed(params) / MAX_SPEED;
    expect(ratio).toBeGreaterThan(0.28);
    expect(ratio).toBeLessThan(0.4);
  });
});

describe('real targets of the keys (reference game video)', () => {
  const radioAcro = () => {
    QuadSimulation.radioControlsByDefault = true;
    QuadSimulation.armingRequired = false;
    try {
      const sim = new QuadSimulation();
      sim.handleKey('Digit1');
      sim.handleKey('KeyT'); // the key feel of the game
      return sim;
    } finally {
      QuadSimulation.radioControlsByDefault = false;
    }
  };

  it('[W] held from the ground climbs to a steady 7 to 9 m/s, and does not keep speeding up', () => {
    const sim = radioAcro();
    const pressed = new Set(['KeyW']);
    const at: Record<number, number> = {};
    for (let i = 1; i <= 12 * 500; i++) {
      sim.step(pressed, PHYSICS_DT);
      if (i % 500 === 0) at[i / 500] = sim.state.velocity.y;
    }
    expect(at[2]).toBeGreaterThan(5.5);
    expect(at[6]).toBeGreaterThan(7);
    expect(at[6]).toBeLessThan(9);
    expect(Math.abs((at[12] ?? 0) - (at[6] ?? 0))).toBeLessThan(0.5); // the plateau
  });

  it('a full push on the pitch stick turns the nose over fast: 360° in under 1 second', () => {
    const sim = new QuadSimulation();
    sim.startHovering(60);
    sim.handleKey('KeyM'); // acro
    const pressed = new Set(['ArrowDown']); // full pitch
    let turned = 0;
    let previous = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
    let time = 0;
    while (turned < 2 * Math.PI && time < 3) {
      sim.step(pressed, PHYSICS_DT);
      const now = new Vector3(1, 0, 0).applyQuaternion(sim.state.orientation);
      turned += previous.angleTo(now);
      previous = now;
      time += PHYSICS_DT;
    }
    expect(time).toBeGreaterThan(0.3);
    expect(time).toBeLessThan(1);
  });

  it('a long dive settles at about 20 m/s or more, not 8 (the speed in the video dives was about 20 m/s)', () => {
    const sim = new QuadSimulation();
    sim.startHovering(300);
    sim.handleKey('KeyM');
    const none = new Set<string>();
    const zero = new Set(['KeyS']); // acro: the lever down, the motors almost off
    for (let i = 0; i < 6 * 500; i++) sim.step(i < 3 * 500 ? zero : none, PHYSICS_DT);
    expect(-sim.state.velocity.y).toBeGreaterThan(15);
  });
});
