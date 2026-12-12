import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { loadRacingQuad, loadTrainerPlane } from '../src/drones/library';
import { analysisLines, analyzeDrone } from '../src/editor/analysis';
import { addPart, movePart, partIndexByTag, resizeSurface, setPartMass, setStaticThrust } from '../src/editor/edit';
import { airplaneParamsFromDrone } from '../src/parts/build';
import { stepAirplane, trimLevelFlight } from '../src/physics/airplane';
import { PHYSICS_DT } from '../src/physics/constants';

const codes = (drone: Parameters<typeof analyzeDrone>[0]) => analyzeDrone(drone).findings.map((f) => f.code);
const ballast = (mass: number, x: number) => ({
  name: 'ballast', mass, position: new Vector3(x, 0, 0), size: new Vector3(0.05, 0.05, 0.05),
});

describe('analysis of the standard trainer', () => {
  const analysis = analyzeDrone(loadTrainerPlane());
  const plane = analysis.airplane!;

  it('mass and center of mass', () => {
    expect(analysis.mass).toBeCloseTo(1, 6);
    expect(analysis.centerOfMass.x).toBeCloseTo(0, 3);
    expect(analysis.quad).toBeUndefined();
  });

  it('is stable, with the margin we measured before (47 %)', () => {
    expect(plane.staticMargin).toBeCloseTo(0.47, 1);
  });

  it('glide and level flight: about 12.4 m/s, throttle about 70 %', () => {
    expect(plane.glideSpeed).toBeCloseTo(12.3, 0);
    expect(plane.glideRatio).toBeGreaterThan(6);
    expect(plane.glideRatio).toBeLessThan(8);
    expect(plane.levelSpeed).toBeCloseTo(12.4, 0);
    expect(plane.levelThrottle).toBeGreaterThan(0.65);
    expect(plane.levelThrottle).toBeLessThan(0.75);
  });

  it('stall speed is lower than the flying speed, and thrust is about the weight', () => {
    expect(plane.stallSpeed).toBeGreaterThan(7);
    expect(plane.stallSpeed).toBeLessThan(plane.levelSpeed! - 2);
    expect(plane.wingArea).toBeCloseTo(0.24, 9);
    expect(plane.wingLoading).toBeCloseTo(1 / 0.24, 6);
    expect(plane.thrustToWeight).toBeCloseTo(10 / 9.81, 2);
  });

  it('has no findings', () => {
    expect(analysis.findings).toEqual([]);
  });

  it('the stall speed formula: lift = weight at CLmax (check with the numbers)', () => {
    // V = sqrt(2 W / (rho S CLmax)): with the same weight, a 1.5 times bigger wing stalls slower
    const bigger = analyzeDrone(resizeSurface(loadTrainerPlane(), 'wing', { spanM: 1.8, scaleMass: false })).airplane!;
    expect(bigger.stallSpeed).toBeLessThan(plane.stallSpeed * 0.85);
  });

  it('what the analysis says matches what the physics does: at the level speed it holds altitude', () => {
    const params = airplaneParamsFromDrone(loadTrainerPlane());
    const trim = trimLevelFlight(params)!;
    expect(trim.speed).toBeCloseTo(plane.levelSpeed!, 9);
    expect(trim.throttle).toBeCloseTo(plane.levelThrottle!, 9);
    const state = trim.state;
    for (let i = 0; i < 5 / PHYSICS_DT; i++) {
      stepAirplane(params, state, { throttle: trim.throttle, elevator: 0, aileron: 0, rudder: 0 }, PHYSICS_DT);
    }
    expect(Math.abs(state.position.y)).toBeLessThan(0.3);
  });
});

describe('the findings of an airplane', () => {
  it('weight at the tail: UNSTABLE, and no glide or level numbers are made up', () => {
    const analysis = analyzeDrone(addPart(loadTrainerPlane(), ballast(0.5, -0.6)));
    expect(analysis.airplane!.staticMargin).toBeLessThan(-0.4);
    expect(analysis.findings.map((f) => f.code)).toContain('unstable');
    expect(analysis.findings.find((f) => f.code === 'unstable')!.severity).toBe('error');
    expect(analysis.airplane!.glideSpeed).toBeUndefined();
    expect(analysis.airplane!.levelSpeed).toBeUndefined();
  });

  it('a margin between 0 and 5 % is only a warning', () => {
    // slide the wing forward until the margin is small
    let drone = loadTrainerPlane();
    const wing = partIndexByTag(drone, 'wing');
    let found = false;
    for (let step = 0; step < 40 && !found; step++) {
      drone = movePart(drone, wing, new Vector3(0.005, 0, 0));
      const margin = analyzeDrone(drone).airplane!.staticMargin;
      if (margin > 0.005 && margin < 0.05) found = true;
    }
    expect(found).toBe(true);
    const analysis = analyzeDrone(drone);
    expect(analysis.findings.map((f) => f.code)).toEqual(['barely-stable']);
    expect(analysis.findings[0]!.severity).toBe('warning');
  });

  it('a weak motor: error when it cannot hold level flight, warning when it needs almost all the power', () => {
    expect(codes(setStaticThrust(loadTrainerPlane(), 2))).toEqual(['weak-motor', 'low-thrust']);
    expect(codes(setStaticThrust(loadTrainerPlane(), 3.5))).toEqual(['high-throttle', 'low-thrust']);
    expect(codes(setStaticThrust(loadTrainerPlane(), 6))).toEqual([]);
  });

  it('a heavier plane needs more speed and throttle', () => {
    const base = analyzeDrone(loadTrainerPlane()).airplane!;
    const heavy = analyzeDrone(addPart(loadTrainerPlane(), ballast(0.2, 0))).airplane!;
    expect(heavy.levelSpeed!).toBeGreaterThan(base.levelSpeed!);
    expect(heavy.levelThrottle!).toBeGreaterThan(base.levelThrottle!);
    expect(heavy.stallSpeed).toBeGreaterThan(base.stallSpeed);
  });

  it('a longer wing flies slower and has less wing loading', () => {
    const base = analyzeDrone(loadTrainerPlane()).airplane!;
    const longer = analyzeDrone(resizeSurface(loadTrainerPlane(), 'wing', { spanM: 1.6 })).airplane!;
    expect(longer.levelSpeed!).toBeLessThan(base.levelSpeed!);
    expect(longer.wingLoading).toBeLessThan(base.wingLoading);
  });
});

describe('analysis of the racing quad', () => {
  const analysis = analyzeDrone(loadRacingQuad());
  const quad = analysis.quad!;

  it('thrust to weight about 9, hover at 33 % power, centered', () => {
    expect(analysis.airplane).toBeUndefined();
    expect(quad.thrustToWeight).toBeCloseTo(9.18, 1);
    expect(quad.hoverMotorFractions.length).toBe(4);
    for (const f of quad.hoverMotorFractions) expect(f).toBeCloseTo(0.33, 1);
    expect(quad.cgOffset).toBeLessThan(0.005);
    expect(analysis.findings).toEqual([]);
  });

  it('a battery moved 12 cm: the CG is off center, front motors work harder', () => {
    const drone = loadRacingQuad();
    const moved = analyzeDrone(movePart(drone, partIndexByTag(drone, 'battery'), new Vector3(0.12, 0, 0)));
    const [m1, m2, m3, m4] = moved.quad!.hoverMotorFractions as [number, number, number, number];
    expect(moved.quad!.cgOffset).toBeCloseTo(0.038, 2);
    expect(m1).toBeGreaterThan(0.38);
    expect(m3).toBeLessThan(0.27);
    expect(m1).toBeCloseTo(m2, 6);
    expect(m3).toBeCloseTo(m4, 6);
    expect(moved.findings.map((f) => f.code)).toEqual(['cg-offset']);
  });

  it('too heavy: sluggish, then it cannot lift', () => {
    const drone = loadRacingQuad();
    const battery = partIndexByTag(drone, 'battery');
    expect(codes(setPartMass(drone, battery, 3.5))).toEqual(['sluggish']);
    const huge = analyzeDrone(setPartMass(drone, battery, 8));
    expect(huge.findings.map((f) => f.code)).toContain('cannot-lift');
    expect(huge.findings.find((f) => f.code === 'cannot-lift')!.severity).toBe('error');
  });

  it('a motor at the limit in hover is reported', () => {
    // T/W about 1.2 and the battery far forward: the front motors are at 100 %
    const drone = loadRacingQuad();
    const battery = partIndexByTag(drone, 'battery');
    const heavy = setPartMass(drone, battery, 4.8); // T/W about 1.1
    const result = codes(movePart(heavy, battery, new Vector3(0.1, 0, 0)));
    expect(result.some((code) => code === 'motor-saturated' || code === 'motor-limit')).toBe(true);
  });
});

describe('the text for the screen', () => {
  it('airplane: has kg and lb, the margin, the speeds and "No problems found."', () => {
    const text = analysisLines(analyzeDrone(loadTrainerPlane())).join('\n');
    expect(text).toContain('Mass:          1.000 kg (2.205 lb)');
    expect(text).toContain('Static margin: 47% (stable)');
    expect(text).toContain('Level flight:  12.4 m/s');
    expect(text).toContain('Stall speed:');
    expect(text).toContain('No problems found.');
  });

  it('findings appear with ERROR or WARNING', () => {
    const lines = analysisLines(analyzeDrone(setStaticThrust(loadTrainerPlane(), 3.5)));
    expect(lines.some((line) => line.startsWith('WARNING: It needs 93% throttle'))).toBe(true);
    expect(lines).not.toContain('No problems found.');
    const unstable = analysisLines(analyzeDrone(addPart(loadTrainerPlane(), ballast(0.5, -0.6))));
    expect(unstable.some((line) => line.startsWith('ERROR: Unstable'))).toBe(true);
  });

  it('quad: hover power of each motor and the CG', () => {
    const text = analysisLines(analyzeDrone(loadRacingQuad())).join('\n');
    expect(text).toContain('Hover power:   M1 33%  M2 33%  M3 33%  M4 33%');
    expect(text).toContain('Thrust/weight: 9.2');
    expect(text).toContain('CG off center:');
  });
});
