import { describe, expect, it } from 'vitest';
import { AcroPilot, FEEL_CURRENT, FEEL_REFERENCE } from '../src/control/acro';
import { stickToRate, RATE_PROFILES } from '../src/control/rates';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

// A drone with the radio keys, armed, in acro mode, optionally with the reference key feel
function acroDrone(reference: boolean): QuadSimulation {
  QuadSimulation.radioControlsByDefault = true;
  QuadSimulation.armingRequired = false;
  try {
    const sim = new QuadSimulation();
    sim.handleKey('Digit1');
    if (reference) sim.handleKey('KeyT');
    return sim;
  } finally {
    QuadSimulation.radioControlsByDefault = false;
  }
}
const climb = (sim: QuadSimulation, seconds: number, samples: number[]) => {
  const pressed = new Set(['KeyW']);
  const seen: number[] = [];
  for (let i = 1; i <= Math.round(seconds / PHYSICS_DT); i++) {
    sim.step(pressed, PHYSICS_DT);
    for (const t of samples) if (i === Math.round(t / PHYSICS_DT)) seen.push(sim.state.velocity.y);
  }
  return seen;
};

const DT = 1 / 500;
function hold(pilot: AcroPilot, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  for (let i = 0; i < seconds / DT; i++) pilot.updateSpring(pressed, DT, false, true);
}

describe('key feel (reference game measurements)', () => {
  it('starts with our own style', () => {
    expect(new AcroPilot().feel).toBe(FEEL_CURRENT);
  });

  it('reference: a tap of the roll key reaches its peak in about 2 frames of 15 fps (0.13 s)', () => {
    const pilot = new AcroPilot();
    pilot.feel = FEEL_REFERENCE;
    hold(pilot, ['ArrowRight'], 0.13);
    expect(pilot.roll).toBeGreaterThan(0.9 * FEEL_REFERENCE.rollPitchMax);
  });

  it('reference: the stick stops within about 0.2 s after the release', () => {
    const pilot = new AcroPilot();
    pilot.feel = FEEL_REFERENCE;
    hold(pilot, ['ArrowRight'], 1);
    hold(pilot, [], 0.2);
    expect(Math.abs(pilot.roll)).toBeLessThan(0.01);
  });

  it('reference: arrows and A/D never push the sticks as far as the current style', () => {
    const current = new AcroPilot();
    const reference = new AcroPilot();
    reference.feel = FEEL_REFERENCE;
    hold(current, ['ArrowUp', 'KeyA'], 2);
    hold(reference, ['ArrowUp', 'KeyA'], 2);
    expect(Math.abs(reference.pitch)).toBeCloseTo(FEEL_REFERENCE.rollPitchMax, 5);
    expect(Math.abs(reference.yaw)).toBeCloseTo(FEEL_REFERENCE.yawMax, 5);
    expect(Math.abs(current.pitch)).toBeCloseTo(1, 5);
    expect(Math.abs(current.yaw)).toBeCloseTo(1, 5);
  });

  it('reference: full arrow stick is about 100-130 deg/s of roll and about 50-60 deg/s of yaw (freestyle rates)', () => {
    const freestyle = RATE_PROFILES.find((preset) => preset.name === 'freestyle')!;
    const roll = (stickToRate(freestyle.roll, FEEL_REFERENCE.rollPitchMax) * 180) / Math.PI;
    const yaw = (stickToRate(freestyle.yaw, FEEL_REFERENCE.yawMax) * 180) / Math.PI;
    expect(roll).toBeGreaterThan(100);
    expect(roll).toBeLessThan(130);
    expect(yaw).toBeGreaterThan(45);
    expect(yaw).toBeLessThan(65);
  });

  it('the throttle keys keep the same speed as A/D in both styles', () => {
    for (const feel of [FEEL_CURRENT, FEEL_REFERENCE]) {
      const pilot = new AcroPilot();
      pilot.feel = feel;
      hold(pilot, ['KeyW', 'KeyD'], 0.1);
      const expected = Math.min(feel.outRate * 0.1, 1);
      expect(pilot.throttle).toBeCloseTo(expected, 2);
    }
  });

  // Reference video 17-48-42 (altitude and speed read from the OSD, one frame per second): [W] held from the ground
  // climbs 1.5, 4.5, 7, 8, 8.5 m/s in the first seconds and stays at about 8 m/s (it does not keep speeding up)
  it('reference: [W] held in acro climbs to a steady 7 to 9 m/s, like the game', () => {
    const [atOne, atTwo, atEight] = climb(acroDrone(true), 8, [1, 2, 8]);
    expect(atOne).toBeGreaterThan(3.5);
    expect(atOne).toBeLessThan(6);
    expect(atTwo).toBeGreaterThan(5.5);
    expect(atEight).toBeGreaterThan(7);
    expect(atEight).toBeLessThan(9);
  });

  it('current style keeps its strong throttle (the motors\' own limit)', () => {
    const [atEight] = climb(acroDrone(false), 8, [8]);
    expect(atEight).toBeGreaterThan(20);
  });

  it('reference: letting go of [W] after the climb holds the height (hover)', () => {
    const sim = acroDrone(true);
    climb(sim, 4, []);
    const idle = new Set<string>();
    for (let i = 0; i < Math.round(4 / PHYSICS_DT); i++) sim.step(idle, PHYSICS_DT);
    expect(Math.abs(sim.state.velocity.y)).toBeLessThan(1); // (the air slows the climb down like a real quad: little by little)
  });
});
