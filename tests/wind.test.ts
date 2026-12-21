import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { AttitudeAssist } from '../src/control/airplaneAssist';
import { loadTrainerPlane } from '../src/drones/library';
import { airplaneParamsFromDrone } from '../src/parts/build';
import { NO_CONTROLS, createAirplaneState, stepAirplane } from '../src/physics/airplane';
import { GRAVITY } from '../src/physics/constants';
import { createQuadState, createRacingQuad, stepQuad, withAirDrag } from '../src/physics/quadcopter';
import { NO_WIND, WIND_PRESETS, Wind, windShear } from '../src/physics/wind';
import type { WindSettings } from '../src/physics/wind';
import { AirplaneSimulation } from '../src/simulations/airplaneSimulation';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import { windInfoLines } from '../src/simulations/windInfo';

const settings = (speed: number, fromDeg: number, gust: number): WindSettings => ({ name: 'test', speed, fromDeg, gust });
const STRONG = WIND_PRESETS[3] as WindSettings;

describe('the wind model', () => {
  it('calm is zero everywhere and at every time', () => {
    const wind = new Wind(WIND_PRESETS[0]);
    for (const t of [0, 1.7, 50]) for (const h of [0, 10, 80]) expect(wind.at(t, h).length()).toBe(0);
  });

  it('without gusts the wind is steady and blows away from where it comes from', () => {
    const head = new Wind(settings(8, 0, 0)).at(3, 10);
    expect(head.x).toBeCloseTo(-8, 9); // from the front: pushes toward -x (a headwind for a vehicle going +x)
    expect(head.y).toBeCloseTo(0, 9);
    expect(head.z).toBeCloseTo(0, 9);
    const right = new Wind(settings(8, 90, 0)).at(3, 10);
    expect(right.x).toBeCloseTo(0, 9);
    expect(right.z).toBeCloseTo(-8, 9); // from the right: pushes toward the left (-z)
    expect(new Wind(settings(5, 0, 0)).at(0, 10).length()).toBeCloseTo(5, 9);
    expect(new Wind(settings(5, 0, 0)).at(0, 10).x).toBe(new Wind(settings(5, 0, 0)).at(1000, 10).x);
  });

  it('the same seed gives the same wind, another seed another wind', () => {
    const a = new Wind(STRONG, 5);
    const b = new Wind(STRONG, 5);
    const c = new Wind(STRONG, 6);
    expect(a.at(12.34, 20).toArray()).toEqual(b.at(12.34, 20).toArray());
    expect(a.at(12.34, 20).toArray()).not.toEqual(c.at(12.34, 20).toArray());
  });

  it('it depends only on the time, not on how it was asked', () => {
    const wind = new Wind(STRONG, 3);
    const first = wind.at(7.5, 15).toArray();
    for (let t = 0; t < 7; t += 0.37) wind.at(t, 15); // ask other times in between
    expect(wind.at(7.5, 15).toArray()).toEqual(first);
  });

  it('the size of the gusts is the one in the settings (RMS), the vertical ones are half', () => {
    const wind = new Wind(settings(0, 0, 2), 11);
    const sum = [0, 0, 0];
    const sumSquares = [0, 0, 0];
    const n = 20000;
    for (let i = 0; i < n; i++) {
      const w = wind.at(i * 0.1, 10).toArray();
      for (let k = 0; k < 3; k++) {
        sum[k]! += w[k]!;
        sumSquares[k]! += w[k]! ** 2;
      }
    }
    const rms = sumSquares.map((s) => Math.sqrt(s / n));
    expect(rms[0]).toBeGreaterThan(1.7);
    expect(rms[0]).toBeLessThan(2.3);
    expect(rms[2]).toBeGreaterThan(1.7);
    expect(rms[2]).toBeLessThan(2.3);
    expect(rms[1]).toBeGreaterThan(0.85);
    expect(rms[1]).toBeLessThan(1.15);
    for (const s of sum) expect(Math.abs(s / n)).toBeLessThan(0.4); // gusts do not push to one side
  });

  it('the gusts are smooth: they never jump from one physics step to the next', () => {
    const wind = new Wind(STRONG, 2);
    let biggest = 0;
    let previous = wind.at(0, 10);
    for (let t = 0.002; t < 60; t += 0.002) {
      const now = wind.at(t, 10);
      biggest = Math.max(biggest, now.distanceTo(previous));
      previous = now;
    }
    expect(biggest).toBeLessThan(0.05); // m/s in 2 ms
    expect(biggest).toBeGreaterThan(0); // but it is not frozen
  });

  it('the gusts have slow swells and quick bumps: there is variation in 1 s and in 30 s', () => {
    const wind = new Wind(settings(0, 0, 3), 4);
    let fast = 0;
    let slow = 0;
    for (let t = 0; t < 600; t += 1) {
      fast = Math.max(fast, Math.abs(wind.at(t + 1, 10).x - wind.at(t, 10).x));
      slow = Math.max(slow, Math.abs(wind.at(t + 30, 10).x - wind.at(t, 10).x));
    }
    expect(fast).toBeGreaterThan(0.3);
    expect(slow).toBeGreaterThan(fast);
  });

  it('the wind is weaker near the ground and stronger up high', () => {
    expect(windShear(10)).toBeCloseTo(1, 9);
    expect(windShear(1)).toBeLessThan(0.7);
    expect(windShear(0)).toBe(windShear(1)); // never zero
    expect(windShear(100)).toBeGreaterThan(1.4);
    expect(windShear(100000)).toBe(1.6); // there is a limit
    const wind = new Wind(settings(6, 0, 0));
    expect(wind.at(0, 100).length()).toBeGreaterThan(wind.at(0, 2).length());
  });

  it('the presets go from calm to strong', () => {
    expect(WIND_PRESETS.map((p) => p.name)).toEqual(['calm', 'light breeze', 'moderate wind', 'strong wind']);
    for (let i = 1; i < WIND_PRESETS.length; i++) {
      expect((WIND_PRESETS[i] as WindSettings).speed).toBeGreaterThan((WIND_PRESETS[i - 1] as WindSettings).speed);
      expect((WIND_PRESETS[i] as WindSettings).gust).toBeGreaterThan((WIND_PRESETS[i - 1] as WindSettings).gust);
    }
  });
});

describe('the quad in the wind', () => {
  const params = withAirDrag(createRacingQuad());
  const stopped = [0, 0, 0, 0];

  it('no wind is the same as before', () => {
    const state = createQuadState();
    state.velocity.set(3, 1, -2);
    const a = stepQuad(params, state, stopped, 0.002);
    const b = stepQuad(params, state, stopped, 0.002, NO_WIND);
    expect(a.velocity.toArray()).toEqual(b.velocity.toArray());
  });

  it('a quad standing still is pushed by the air, in the direction of the wind', () => {
    const state = createQuadState();
    state.position.y = 50;
    const wind = new Vector3(-6, 0, 0); // a headwind: the air goes toward -x
    const dt = 0.002;
    const next = stepQuad(params, state, stopped, dt, wind);
    // relative speed 6 m/s: drag = (0.6 + 0.02 * 6) * 6 = 4.32 N, mass 0.6 kg -> 7.2 m/s2
    expect(next.velocity.x / dt).toBeCloseTo(-7.2, 6);
    expect(next.velocity.y / dt).toBeCloseTo(-GRAVITY, 6);
  });

  it('a quad that moves with the wind feels no drag at all', () => {
    const state = createQuadState();
    state.velocity.set(-6, 0, 3);
    const dt = 0.002;
    const next = stepQuad(params, state, stopped, dt, new Vector3(-6, 0, 3));
    expect(next.velocity.x).toBeCloseTo(-6, 12);
    expect(next.velocity.z).toBeCloseTo(3, 12);
  });

  it('in the simulation the quad drifts downwind, and the gusts make it move differently', () => {
    const fly = (wind: Wind) => {
      const sim = new QuadSimulation();
      sim.setWind(wind);
      const pressed = new Set(['KeyW']);
      for (let i = 0; i < 6 * 500; i++) sim.step(pressed, 1 / 500);
      return sim.state.position.clone();
    };
    const calm = fly(new Wind());
    const windy = fly(new Wind(WIND_PRESETS[2], 1));
    expect(Math.abs(calm.x)).toBeLessThan(4); // (a small lean at the take-off goes on with little air drag)
    expect(windy.x).toBeLessThan(calm.x - 5); // pushed toward -x
    expect(windy.z).toBeLessThan(calm.z - 0.5); // and a little to the left (wind from the right)
    expect(fly(new Wind(WIND_PRESETS[2], 1)).toArray()).toEqual(windy.toArray()); // repeatable
    expect(fly(new Wind(WIND_PRESETS[2], 2)).toArray()).not.toEqual(windy.toArray());
  });
});

describe('the airplane in the wind', () => {
  const plane = airplaneParamsFromDrone(loadTrainerPlane());

  it('an airplane that moves with the air feels nothing: it just falls', () => {
    const state = createAirplaneState();
    state.position.y = 100;
    state.velocity.set(-10, 0, 0);
    const dt = 0.002;
    const next = stepAirplane(plane, state, dt, NO_CONTROLS, new Vector3(-10, 0, 0));
    expect(next.velocity.x).toBeCloseTo(-10, 9);
    expect(next.velocity.y / dt).toBeCloseTo(-GRAVITY, 6);
    expect(next.omega.length()).toBeLessThan(1e-9);
  });

  it('standing still in a 12 m/s headwind is the same as flying at 12 m/s in calm air', () => {
    const dt = 0.002;
    const flying = createAirplaneState();
    flying.position.y = 100;
    flying.velocity.set(12, 0, 0);
    const standing = createAirplaneState();
    standing.position.y = 100;
    const a = stepAirplane(plane, flying, dt, { ...NO_CONTROLS, elevator: 0.3 });
    const b = stepAirplane(plane, standing, dt, { ...NO_CONTROLS, elevator: 0.3 }, new Vector3(-12, 0, 0));
    // the change of velocity is the same: only the speed relative to the air matters
    expect(b.velocity.x - 0).toBeCloseTo(a.velocity.x - 12, 9);
    expect(b.velocity.y).toBeCloseTo(a.velocity.y, 9);
    expect(b.omega.toArray()).toEqual(a.omega.toArray());
  });

  it('a vertical gust (an updraft) lifts the airplane: more lift, same airspeed along x', () => {
    const dt = 0.002;
    const state = createAirplaneState();
    state.position.y = 100;
    state.velocity.set(12.4, 0, 0);
    const calm = stepAirplane(plane, state, dt, NO_CONTROLS);
    const updraft = stepAirplane(plane, state, dt, NO_CONTROLS, new Vector3(0, 4, 0));
    expect(updraft.velocity.y).toBeGreaterThan(calm.velocity.y);
  });

  it('the assist measures the angle of attack against the air, not against the ground', () => {
    const state = createAirplaneState();
    state.position.y = 25;
    state.velocity.set(12, 0, 0); // level over the ground
    const assist = new AttitudeAssist();
    expect(assist.update(state, 0, 0, 0.002).protecting).toBe(false);
    // In a strong updraft the air hits the wing from below: a high angle of attack,
    // even though the ground speed is level
    const air = new Vector3(0, 6, 0); // the airplane moves DOWN relative to the air
    const stalled = new AttitudeAssist().update(state, 0, 0, 0.002, false, state.velocity.clone().sub(air));
    expect(stalled.protecting).toBe(true);
  });

  it('simulation: with a headwind the ground speed is lower than the airspeed', () => {
    const sim = new AirplaneSimulation();
    sim.setWind(new Wind(settings(8, 0, 0), 1));
    sim.handleKey('KeyF');
    for (let i = 0; i < 10 * 500; i++) sim.step(new Set(), 1 / 500);
    const lines = sim.infoLines().join('\n');
    const airspeed = Number(/Airspeed: ([\d.]+) m\/s/.exec(lines)![1]);
    const ground = Math.hypot(sim.state.velocity.x, sim.state.velocity.z);
    // wind 8 m/s at 10 m, and about 8 * 1.2 at 25 m of height
    expect(airspeed - ground).toBeGreaterThan(7);
    expect(airspeed).toBeGreaterThan(10);
    expect(lines).toContain('Wind:     test');
  });

  it('simulation: with a moderate wind and gusts it keeps flying for 20 s and holds the altitude', () => {
    const sim = new AirplaneSimulation();
    sim.setWind(new Wind(WIND_PRESETS[2], 9));
    sim.handleKey('KeyF');
    let lowest = Infinity;
    let highest = 0;
    for (let i = 0; i < 20 * 500; i++) {
      sim.step(new Set(), 1 / 500);
      lowest = Math.min(lowest, sim.state.position.y);
      highest = Math.max(highest, sim.state.position.y);
    }
    expect(sim.infoLines().join('\n')).toContain('flying');
    expect(lowest).toBeGreaterThan(15);
    expect(highest).toBeLessThan(35);
  });

  it('simulation: it survives 20 s of strong wind with different gusts, still flying and not on the ground', () => {
    for (const seed of [1, 2, 3, 4]) {
      const sim = new AirplaneSimulation();
      sim.setWind(new Wind(STRONG, seed));
      sim.handleKey('KeyF');
      let lowest = Infinity;
      for (let i = 0; i < 20 * 500; i++) {
        sim.step(new Set(), 1 / 500);
        lowest = Math.min(lowest, sim.state.position.y);
      }
      expect(sim.infoLines().join('\n')).toContain('flying');
      expect(lowest).toBeGreaterThan(8);
    }
  });

  it('simulation: reset starts the gusts again (same wind, same flight)', () => {
    const flight = (sim: AirplaneSimulation) => {
      sim.handleKey('KeyF');
      for (let i = 0; i < 3 * 500; i++) sim.step(new Set(), 1 / 500);
      return sim.state.position.toArray();
    };
    const sim = new AirplaneSimulation();
    sim.setWind(new Wind(WIND_PRESETS[3], 4));
    const first = flight(sim);
    sim.reset();
    expect(flight(sim)).toEqual(first);
  });
});

describe('the lines about the wind', () => {
  it('calm', () => {
    const lines = windInfoLines(new Wind(), new Vector3(), new Vector3(10, 0, 0));
    expect(lines).toEqual(['Airspeed: 10.0 m/s (36 km/h)', 'Wind:     calm [N to change]']);
  });

  it('with wind: the name, the speed now and the airspeed (not the ground speed)', () => {
    const lines = windInfoLines(new Wind(WIND_PRESETS[1]), new Vector3(-3, 1, 0), new Vector3(10, 0, 0));
    expect(lines[0]).toBe('Airspeed: 13.0 m/s (47 km/h)'); // 10 - (-3) = 13, and 1 m/s vertical: sqrt(169 + 1) = 13.04
    expect(lines[1]).toBe('Wind:     light breeze, now 3.0 m/s [N to change]'); // the air that is given, not the preset
  });
});
