import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { loadRacingQuad, loadStandardDrone, loadTrainerPlane } from '../src/drones/library';
import type { AirplaneDrone } from '../src/drones/schema';
import { movePart, partIndexByTag, renamePart, resizeSurface, setPartMass, setQuadArmLength } from '../src/editor/edit';
import { EditorState } from '../src/editor/editorState';
import {
  cmToMeters, formatNumber, massFromDisplay, massToDisplay, metersToCm, otherUnit, quadArmLength, surfaceGroups,
} from '../src/editor/fields';
import { createSimulation } from '../src/simulations/factory';
import { AirplaneSimulation } from '../src/simulations/airplaneSimulation';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import { LB_PER_KG } from '../src/units';

describe('EditorState', () => {
  it('starts from a copy: editing does not touch the drone it was given', () => {
    const original = loadTrainerPlane();
    const state = new EditorState(original);
    const battery = partIndexByTag(state.drone, 'battery');
    expect(state.apply((d) => setPartMass(d, battery, 0.5))).toBe(true);
    expect(original.parts[battery]!.mass).toBeCloseTo(0.19, 9);
    expect(state.drone.parts[battery]!.mass).toBeCloseTo(0.5, 9);
  });

  it('a refused edit keeps the drone and gives a message; the next good edit clears it', () => {
    const state = new EditorState(loadTrainerPlane());
    const before = state.drone;
    const wing = partIndexByTag(state.drone, 'wing');
    expect(state.apply((d) => setPartMass(d, wing, -1))).toBe(false);
    expect(state.message).toContain('greater than 0');
    expect(state.drone).toBe(before);
    expect(state.canUndo).toBe(false);
    expect(state.apply((d) => setPartMass(d, wing, 0.3))).toBe(true);
    expect(state.message).toBe('');
  });

  it('undo goes back step by step, then says there is nothing to undo', () => {
    const state = new EditorState(loadTrainerPlane());
    const battery = partIndexByTag(state.drone, 'battery');
    state.apply((d) => setPartMass(d, battery, 0.3));
    state.apply((d) => setPartMass(d, battery, 0.4));
    expect(state.canUndo).toBe(true);
    expect(state.undo()).toBe(true);
    expect(state.drone.parts[battery]!.mass).toBeCloseTo(0.3, 9);
    expect(state.undo()).toBe(true);
    expect(state.drone.parts[battery]!.mass).toBeCloseTo(0.19, 9);
    expect(state.undo()).toBe(false);
  });

  it('the analysis follows the edits', () => {
    const state = new EditorState(loadTrainerPlane());
    const before = state.analysis;
    expect(state.analysis).toBe(before); // computed once per change
    const wing = partIndexByTag(state.drone, 'wing');
    state.apply((d) => movePart(d, wing, new Vector3(0.2, 0, 0)));
    expect(state.analysis).not.toBe(before);
    expect(state.analysis.airplane!.staticMargin).toBeLessThan(0);
    expect(state.analysis.findings.map((f) => f.code)).toContain('unstable');
    state.undo();
    expect(state.analysis.airplane!.staticMargin).toBeCloseTo(0.47, 1);
  });

  it('applyAirplane and applyQuad refuse the wrong type of drone', () => {
    const quad = new EditorState(loadRacingQuad());
    expect(quad.applyAirplane((d) => resizeSurface(d, 'wing', { spanM: 1 }))).toBe(false);
    expect(quad.message).toBe('This edit is only for airplanes');
    const plane = new EditorState(loadTrainerPlane());
    expect(plane.applyQuad((d) => setQuadArmLength(d, 0.2))).toBe(false);
    expect(plane.message).toBe('This edit is only for quads');
  });

  it('load replaces the drone (a file, or the standard one) and can be undone', () => {
    const state = new EditorState(loadTrainerPlane());
    const battery = partIndexByTag(state.drone, 'battery');
    state.apply((d) => setPartMass(d, battery, 0.5));
    state.load(loadStandardDrone('airplane'));
    expect(state.drone.parts[battery]!.mass).toBeCloseTo(0.19, 9);
    expect(state.undo()).toBe(true);
    expect(state.drone.parts[battery]!.mass).toBeCloseTo(0.5, 9);
  });

  it('fail sets a message', () => {
    const state = new EditorState(loadTrainerPlane());
    state.fail('a file problem');
    expect(state.message).toBe('a file problem');
  });

  it('renamePart renames and refuses an empty name', () => {
    const state = new EditorState(loadTrainerPlane());
    expect(state.apply((d) => renamePart(d, 0, '  big wing '))).toBe(true);
    expect(state.drone.parts[0]!.name).toBe('big wing');
    expect(state.apply((d) => renamePart(d, 0, '   '))).toBe(false);
    expect(state.message).toBe('The name cannot be empty');
  });

  it('keeps at most 100 steps of history', () => {
    const state = new EditorState(loadTrainerPlane());
    for (let i = 0; i < 130; i++) state.apply((d) => setPartMass(d, 0, 0.2 + i * 0.001));
    let undone = 0;
    while (state.undo()) undone++;
    expect(undone).toBe(100);
  });
});

describe('field helpers', () => {
  it('mass in kg and lb', () => {
    expect(massToDisplay(1, 'kg')).toBe(1);
    expect(massToDisplay(1, 'lb')).toBeCloseTo(LB_PER_KG, 9);
    expect(massFromDisplay(2.20462, 'lb')).toBeCloseTo(1, 9);
    expect(massFromDisplay(0.5, 'kg')).toBe(0.5);
    expect(otherUnit('kg')).toBe('lb');
    expect(otherUnit('lb')).toBe('kg');
  });

  it('numbers for the fields have no floating point noise', () => {
    expect(formatNumber(0.1 + 0.2, 3)).toBe('0.3');
    expect(formatNumber(0.18000000001, 4)).toBe('0.18');
    expect(formatNumber(8.83883476, 2)).toBe('8.84');
    expect(cmToMeters(metersToCm(0.123))).toBeCloseTo(0.123, 12);
  });

  it('the airplane groups: wing, tail and fin with their sizes', () => {
    const groups = surfaceGroups(loadTrainerPlane());
    expect(groups.map((g) => g.tag)).toEqual(['wing', 'tail', 'fin']);
    const [wing, tail, fin] = groups as [ReturnType<typeof surfaceGroups>[0], ReturnType<typeof surfaceGroups>[0], ReturnType<typeof surfaceGroups>[0]];
    expect(wing.spanM).toBeCloseTo(1.2, 9);
    expect(wing.chordM).toBeCloseTo(0.2, 9);
    expect(wing.incidenceDeg).toBeCloseTo(3, 9);
    expect(tail.spanM).toBeCloseTo(0.4, 9);
    expect(tail.chordM).toBeCloseTo(0.1, 9);
    expect(tail.incidenceDeg).toBeCloseTo(-4, 9);
    expect(fin.hasIncidence).toBe(false);
    expect(fin.spanM).toBeCloseTo(0.2, 9);
  });

  it('a drone without a tail has no tail group', () => {
    const plane: AirplaneDrone = loadTrainerPlane();
    plane.surfaces = plane.surfaces.filter((s) => s.attachedTo !== 'tail');
    expect(surfaceGroups(plane).map((g) => g.tag)).toEqual(['wing', 'fin']);
  });

  it('the arm length of the quad matches what the physics uses, and follows the edit', () => {
    const quad = loadRacingQuad();
    expect(quadArmLength(quad)).toBeCloseTo(0.125, 4);
    expect(quadArmLength(setQuadArmLength(quad, 0.17))).toBeCloseTo(0.17, 9);
  });
});

describe('simulations built from an edited drone', () => {
  it('the factory builds the right simulation for each type', () => {
    expect(createSimulation(loadRacingQuad())).toBeInstanceOf(QuadSimulation);
    expect(createSimulation(loadTrainerPlane())).toBeInstanceOf(AirplaneSimulation);
  });

  it('the simulation uses the edited mass, and keeps the drone it was built from', () => {
    const drone = loadTrainerPlane();
    const heavy = setPartMass(drone, partIndexByTag(drone, 'battery'), 0.39);
    const sim = createSimulation(heavy);
    expect(sim.mass).toBeCloseTo(1.2, 6);
    expect(sim.drone).toBe(heavy);
    expect(sim.title).toContain(heavy.name);
    expect(sim.partLines.some((line) => line.startsWith('TOTAL') && line.includes('1.200'))).toBe(true);
    expect(new AirplaneSimulation().mass).toBeCloseTo(1, 6); // the default is still the file
  });

  it('a quad with a longer arm and a heavier battery still hovers in the simulation', () => {
    const base = loadRacingQuad();
    const edited = setPartMass(setQuadArmLength(base, 0.15), partIndexByTag(base, 'battery'), 0.25);
    const sim = new QuadSimulation(edited);
    const pressed = new Set(['KeyW']);
    for (let i = 0; i < 1.5 * 500; i++) sim.step(pressed, 1 / 500);
    expect(sim.state.position.y).toBeGreaterThan(0.5);
    expect(Number.isFinite(sim.state.position.y)).toBe(true);
  });
});
