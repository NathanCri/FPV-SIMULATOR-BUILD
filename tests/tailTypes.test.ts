import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { loadRacingQuad, loadTrainerPlane } from '../src/drones/library';
import { droneToObject } from '../src/drones/schema';
import type { AirplaneDrone } from '../src/drones/schema';
import { analyzeDrone } from '../src/editor/analysis';
import { cloneDrone, detectTailType, movePart, partIndexByTag, removePart, setTailType } from '../src/editor/edit';
import { EditError } from '../src/editor/edit';
import { createSimulation } from '../src/simulations/factory';

const partOf = (drone: AirplaneDrone, tag: string) => drone.parts[partIndexByTag(drone, tag)]!;
const tailSurface = (drone: AirplaneDrone) => drone.surfaces.find((s) => s.attachedTo === 'tail')!;

describe('detectTailType', () => {
  it('the standard trainer has a conventional tail', () => {
    expect(detectTailType(loadTrainerPlane())).toBe('conventional');
  });

  it('knows a canard and a T-tail from their position', () => {
    const plane = loadTrainerPlane();
    expect(detectTailType(setTailType(plane, 'canard'))).toBe('canard');
    expect(detectTailType(setTailType(plane, 't-tail'))).toBe('t-tail');
  });

  it('a tail moved in front of the wing by hand is a canard', () => {
    const plane = loadTrainerPlane();
    expect(detectTailType(movePart(plane, partIndexByTag(plane, 'tail'), new Vector3(0.8, 0, 0)))).toBe('canard');
  });

  it('custom when the wing or the tail part is missing', () => {
    const plane = loadTrainerPlane();
    const noTag = cloneDrone(plane);
    delete (noTag.parts[partIndexByTag(noTag, 'tail')] as { tag?: string }).tag;
    noTag.surfaces = noTag.surfaces.filter((s) => s.attachedTo !== 'tail');
    expect(detectTailType(noTag)).toBe('custom');
    expect(() => setTailType(noTag, 'canard')).toThrow(EditError);
  });
});

describe('T-tail', () => {
  const plane = loadTrainerPlane();
  const t = setTailType(plane, 't-tail');

  it('the tail is on top of the fin, at the same x', () => {
    const fin = plane.surfaces.find((s) => s.attachedTo === 'fin')!;
    expect(partOf(t, 'tail').position.y).toBeCloseTo(fin.position.y + fin.span / 2, 9);
    expect(partOf(t, 'tail').position.x).toBeCloseTo(partOf(plane, 'tail').position.x, 9);
    expect(tailSurface(t).position.y).toBeCloseTo(0.16, 9);
    expect(tailSurface(t).incidenceDeg).toBe(-4);
    expect(tailSurface(t).control?.effectDeg).toBe(-6);
  });

  it('in this model the height changes almost nothing', () => {
    const a = analyzeDrone(plane).airplane!;
    const b = analyzeDrone(t).airplane!;
    expect(Math.abs(b.staticMargin - a.staticMargin)).toBeLessThan(0.03);
    expect(Math.abs(b.levelSpeed! - a.levelSpeed!)).toBeLessThan(0.5);
    expect(analyzeDrone(t).findings).toEqual([]);
  });

  it('needs a fin', () => {
    const noFin = cloneDrone(plane);
    noFin.surfaces = noFin.surfaces.filter((s) => s.attachedTo !== 'fin');
    expect(() => setTailType(noFin, 't-tail')).toThrow(/needs a vertical fin/);
  });
});

describe('canard', () => {
  const plane = loadTrainerPlane();
  const canard = setTailType(plane, 'canard');

  it('the small surface is in front of the wing, with a higher angle and a reversed elevator', () => {
    expect(partOf(canard, 'tail').position.x).toBeCloseTo(partOf(plane, 'wing').position.x + 0.32, 9);
    expect(tailSurface(canard).position.x).toBeCloseTo(0.3, 9);
    expect(tailSurface(canard).incidenceDeg).toBe(7);
    expect(tailSurface(canard).control?.effectDeg).toBe(6);
  });

  it('the battery moves 10 cm forward to keep the balance', () => {
    expect(partOf(canard, 'battery').position.x).toBeCloseTo(partOf(plane, 'battery').position.x + 0.1, 9);
  });

  it('it is stable, balanced and can fly level, with no findings', () => {
    const analysis = analyzeDrone(canard);
    expect(analysis.airplane!.staticMargin).toBeGreaterThan(0.08);
    expect(analysis.airplane!.staticMargin).toBeLessThan(0.3);
    expect(analysis.airplane!.levelSpeed).toBeGreaterThan(9);
    expect(analysis.airplane!.levelSpeed).toBeLessThan(15);
    expect(analysis.airplane!.levelThrottle).toBeLessThan(0.85);
    expect(analysis.findings).toEqual([]);
  });

  it('going back to conventional gives exactly the original airplane', () => {
    const back = setTailType(canard, 'conventional');
    expect(droneToObject(back)).toEqual(droneToObject(plane));
  });

  it('canard to T-tail also moves the battery back', () => {
    const t = setTailType(canard, 't-tail');
    expect(partOf(t, 'battery').position.x).toBeCloseTo(partOf(plane, 'battery').position.x, 9);
    expect(detectTailType(t)).toBe('t-tail');
  });

  it('the same type twice changes nothing (the battery is not moved again)', () => {
    const again = setTailType(canard, 'canard');
    expect(droneToObject(again)).toEqual(droneToObject(canard));
  });

  it('the original drone is never changed', () => {
    const before = droneToObject(plane);
    setTailType(plane, 'canard');
    setTailType(plane, 't-tail');
    expect(droneToObject(plane)).toEqual(before);
  });

  it('flies in the simulation with the assist: holds the altitude and the wings level', () => {
    const sim = createSimulation(canard);
    sim.handleKey('KeyF');
    const steps = 12 * 500;
    for (let i = 0; i < steps; i++) sim.step(new Set(), 1 / 500);
    expect(Math.abs(sim.state.position.y - 25)).toBeLessThan(4);
    expect(sim.state.position.x).toBeGreaterThan(80);
    expect(sim.infoLines().join(' ')).toContain('flying');
  });

  it('answers the stick the right way: pulling back climbs, pushing down descends', () => {
    const fly = (key: string) => {
      const sim = createSimulation(canard);
      sim.handleKey('KeyF');
      for (let i = 0; i < 4 * 500; i++) sim.step(new Set([key]), 1 / 500);
      return sim.state.position.y;
    };
    expect(fly('ArrowDown')).toBeGreaterThan(26.5); // nose up: climbs
    expect(fly('ArrowUp')).toBeLessThan(23.5); // nose down: descends
  });
});

describe('controls that work backwards are found', () => {
  it('the standard airplane and a T-tail or canard made by the editor have correct controls', () => {
    for (const drone of [loadTrainerPlane(), setTailType(loadTrainerPlane(), 't-tail'), setTailType(loadTrainerPlane(), 'canard')]) {
      expect(analyzeDrone(drone).findings.filter((f) => f.code.startsWith('reversed'))).toEqual([]);
    }
  });

  it('a tail moved to the nose by hand keeps the old elevator: reported as reversed', () => {
    const plane = loadTrainerPlane();
    const moved = movePart(plane, partIndexByTag(plane, 'tail'), new Vector3(0.9, 0, 0));
    expect(analyzeDrone(moved).findings.map((f) => f.code)).toContain('reversed-elevator');
  });

  it('ailerons and rudder with the wrong sign are reported', () => {
    const plane = cloneDrone(loadTrainerPlane());
    for (const surface of plane.surfaces) if (surface.control && surface.control.channel !== 'elevator') surface.control.effectDeg *= -1;
    const codes = analyzeDrone(plane).findings.map((f) => f.code);
    expect(codes).toContain('reversed-ailerons');
    expect(codes).toContain('reversed-rudder');
    expect(codes).not.toContain('reversed-elevator');
  });

  it('a plane without an elevator is not accused of reversing it', () => {
    const plane = cloneDrone(loadTrainerPlane());
    for (const surface of plane.surfaces) if (surface.control?.channel === 'elevator') delete surface.control;
    expect(analyzeDrone(plane).findings.map((f) => f.code)).not.toContain('reversed-elevator');
  });

  it('removing the tail part is refused (the surface is fixed to it)', () => {
    const plane = loadTrainerPlane();
    expect(() => removePart(plane, partIndexByTag(plane, 'tail'))).toThrow(EditError);
  });

  it('the quad is not an airplane: no control checks', () => {
    expect(analyzeDrone(loadRacingQuad()).findings).toEqual([]);
  });
});
