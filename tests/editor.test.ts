import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { loadRacingQuad, loadTrainerPlane } from '../src/drones/library';
import { droneProblems, droneToJson, parseDroneText } from '../src/drones/schema';
import type { AirplaneDrone, Drone } from '../src/drones/schema';
import {
  EditError, addPart, cloneDrone, movePart, partIndexByTag, removePart, resizeSurface,
  setIncidence, setPartMass, setPartPosition, setPartSize, setQuadArmLength, setStaticThrust,
} from '../src/editor/edit';
import { airplaneParamsFromDrone, quadParamsFromDrone } from '../src/parts/build';
import { massProperties } from '../src/parts/massProperties';
import { trimGlide } from '../src/physics/airplane';
import { staticMargin } from '../src/physics/airplaneStability';
import { mainChord } from '../src/drones/report';

const margin = (drone: AirplaneDrone) => staticMargin(airplaneParamsFromDrone(drone), mainChord(drone));
const plane = () => loadTrainerPlane();
const quad = () => loadRacingQuad();

describe('the standard files have what the editor needs', () => {
  it('the airplane parts have tags and the surfaces are attached to them', () => {
    const drone = plane();
    for (const tag of ['wing', 'tail', 'fin', 'motor', 'battery']) expect(partIndexByTag(drone, tag)).toBeGreaterThanOrEqual(0);
    expect(drone.surfaces.map((s) => s.attachedTo)).toEqual(['wing', 'wing', 'tail', 'fin']);
    expect(drone.propulsion.attachedTo).toBe('motor');
  });

  it('attachedTo must name a part that exists', () => {
    const file = JSON.parse(droneToJson(plane())) as { surfaces: { attachedTo: string }[]; propulsion: { attachedTo: string } };
    file.surfaces[0]!.attachedTo = 'wingg';
    file.propulsion.attachedTo = 'engine';
    expect(() => parseDroneText(JSON.stringify(file))).toThrow(/there is no part with the tag "wingg"/);
    expect(() => parseDroneText(JSON.stringify(file))).toThrow(/propulsion.attachedTo: there is no part with the tag "engine"/);
  });

  it('attachedTo survives saving and loading', () => {
    const again = parseDroneText(droneToJson(plane())) as AirplaneDrone;
    expect(again.surfaces[0]?.attachedTo).toBe('wing');
    expect(again.propulsion.attachedTo).toBe('motor');
  });
});

describe('edits never change the original', () => {
  it('cloneDrone shares nothing with the original', () => {
    const original = plane();
    const copy = cloneDrone(original);
    copy.parts[0]!.position.set(9, 9, 9);
    copy.surfaces[0]!.position.set(9, 9, 9);
    copy.propulsion.position.set(9, 9, 9);
    expect(original.parts[0]!.position.x).not.toBe(9);
    expect(original.surfaces[0]!.position.x).not.toBe(9);
    expect(original.propulsion.position.x).not.toBe(9);
  });

  it('every edit returns a new drone and leaves the old one as it was', () => {
    const before = droneToJson(plane());
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    const results: Drone[] = [
      setPartMass(drone, battery, 0.3),
      movePart(drone, battery, new Vector3(0.05, 0, 0)),
      setPartPosition(drone, battery, new Vector3(0.05, 0, 0)),
      setPartSize(drone, battery, new Vector3(0.1, 0.1, 0.1)),
      addPart(drone, { name: 'ballast', mass: 0.1, position: new Vector3(0.3, 0, 0), size: new Vector3(0.02, 0.02, 0.02) }),
      removePart(drone, battery),
      setIncidence(drone, 'tail', -2),
      resizeSurface(drone, 'wing', { spanM: 1.5 }),
      setStaticThrust(drone, 12),
    ];
    expect(droneToJson(drone)).toBe(before);
    for (const result of results) {
      expect(result).not.toBe(drone);
      expect(droneProblems(result)).toEqual([]);
    }
  });
});

describe('parts: mass, position, size, add and remove', () => {
  it('setPartMass changes the total mass and rejects bad numbers', () => {
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    const heavier = setPartMass(drone, battery, 0.29); // was 0.19
    expect(massProperties(heavier.parts).mass).toBeCloseTo(1.1, 9);
    for (const bad of [0, -1, Number.NaN]) expect(() => setPartMass(drone, battery, bad)).toThrow(EditError);
    expect(() => setPartMass(drone, 99, 1)).toThrow(/no part number 99/);
  });

  it('moving the battery moves the center of mass by mass/total', () => {
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    const before = massProperties(drone.parts).centerOfMass.x;
    const moved = movePart(drone, battery, new Vector3(0.05, 0, 0));
    expect(massProperties(moved.parts).centerOfMass.x - before).toBeCloseTo((0.19 * 0.05) / 1, 9);
  });

  it('a battery forward makes the plane more stable, a battery back less (as in the earlier tests)', () => {
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    const forward = margin(movePart(drone, battery, new Vector3(0.05, 0, 0)));
    const back = margin(movePart(drone, battery, new Vector3(-0.05, 0, 0)));
    expect(forward).toBeGreaterThan(margin(drone));
    expect(back).toBeLessThan(margin(drone));
    expect(forward).toBeCloseTo(0.51, 1);
    expect(back).toBeCloseTo(0.42, 1);
  });

  it('setPartPosition puts the part where you say', () => {
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    const moved = setPartPosition(drone, battery, new Vector3(0.1, 0.02, 0));
    expect(moved.parts[battery]!.position.toArray()).toEqual([0.1, 0.02, 0]);
  });

  it('setPartSize changes the box (and so the inertia, not the mass)', () => {
    const drone = plane();
    const wing = partIndexByTag(drone, 'wing');
    const bigger = setPartSize(drone, wing, new Vector3(0.2, 0.015, 2));
    expect(massProperties(bigger.parts).mass).toBeCloseTo(1, 9);
    expect(massProperties(bigger.parts).inertia.xx).toBeGreaterThan(massProperties(drone.parts).inertia.xx);
  });

  it('addPart adds mass; a part with a tag that already exists is refused', () => {
    const drone = plane();
    const ballast = { name: 'ballast', mass: 0.1, position: new Vector3(0.3, 0, 0), size: new Vector3(0.02, 0.02, 0.02) };
    const heavier = addPart(drone, ballast);
    expect(heavier.parts.length).toBe(11);
    expect(massProperties(heavier.parts).mass).toBeCloseTo(1.1, 9);
    expect(() => addPart(drone, { ...ballast, tag: 'wing' })).toThrow(/tag "wing" is used twice/);
    expect(() => addPart(drone, { ...ballast, mass: -1 })).toThrow(EditError);
  });

  it('removePart removes a free part, but not a motor or a part with things fixed to it', () => {
    const drone = plane();
    const battery = partIndexByTag(drone, 'battery');
    expect(removePart(drone, battery).parts.length).toBe(9);
    expect(() => removePart(drone, partIndexByTag(drone, 'wing'))).toThrow(/left wing, right wing are fixed to it/);
    expect(() => removePart(drone, partIndexByTag(drone, 'motor'))).toThrow(/the motor is fixed to it/);
    expect(() => removePart(drone, partIndexByTag(drone, 'tail'))).toThrow(/horizontal tail is fixed to it/);
    const racer = quad();
    expect(() => removePart(racer, partIndexByTag(racer, 'motor2'))).toThrow(/needs its 4 motors/);
    expect(removePart(racer, partIndexByTag(racer, 'battery')).parts.length).toBe(9);
  });
});

describe('things fixed to a part move with it', () => {
  it('moving the wing part moves both wing halves, and only them', () => {
    const drone = plane();
    const before = drone.surfaces.map((s) => s.position.clone());
    const moved = movePart(drone, partIndexByTag(drone, 'wing'), new Vector3(0.05, 0.01, 0));
    expect(moved.surfaces[0]!.position.x).toBeCloseTo(before[0]!.x + 0.05, 9);
    expect(moved.surfaces[1]!.position.y).toBeCloseTo(before[1]!.y + 0.01, 9);
    expect(moved.surfaces[0]!.position.z).toBe(before[0]!.z);
    expect(moved.surfaces[2]!.position.toArray()).toEqual(before[2]!.toArray()); // tail did not move
    expect(moved.surfaces[3]!.position.toArray()).toEqual(before[3]!.toArray()); // fin did not move
    expect(moved.propulsion.position.toArray()).toEqual(drone.propulsion.position.toArray());
  });

  it('moving the motor part moves the thrust point', () => {
    const drone = plane();
    const moved = movePart(drone, partIndexByTag(drone, 'motor'), new Vector3(0, 0.03, 0));
    expect(moved.propulsion.position.y).toBeCloseTo(0.03, 9);
  });

  it('wing forward = less stable, wing back = more stable', () => {
    const drone = plane();
    const wing = partIndexByTag(drone, 'wing');
    const base = margin(drone);
    const forward = margin(movePart(drone, wing, new Vector3(0.05, 0, 0)));
    const back = margin(movePart(drone, wing, new Vector3(-0.05, 0, 0)));
    expect(forward).toBeLessThan(base);
    expect(back).toBeGreaterThan(base);
    // 5 cm is a quarter of the 20 cm chord: the margin changes by about 20 points
    expect(base - forward).toBeGreaterThan(0.15);
    expect(base - forward).toBeLessThan(0.3);
  });

  it('a wing that moves far enough forward makes the plane unstable', () => {
    const drone = plane();
    const far = movePart(drone, partIndexByTag(drone, 'wing'), new Vector3(0.2, 0, 0));
    expect(margin(far)).toBeLessThan(0);
  });
});

describe('resizing the wing, the tail and the fin', () => {
  it('a longer wing: more area, higher aspect ratio, heavier, still symmetric', () => {
    const drone = plane();
    const longer = resizeSurface(drone, 'wing', { spanM: 1.5 });
    const [left, right] = longer.surfaces as [AirplaneDrone['surfaces'][0], AirplaneDrone['surfaces'][0]];
    expect(left.span + right.span).toBeCloseTo(1.5, 9);
    expect(left.area + right.area).toBeCloseTo(0.3, 9); // chord 0.2 kept
    expect(left.aspectRatio).toBeCloseTo(7.5, 9);
    expect(left.position.z).toBeCloseTo(-0.375, 9);
    expect(right.position.z).toBeCloseTo(0.375, 9);
    const wing = longer.parts[partIndexByTag(longer, 'wing')]!;
    expect(wing.size.z).toBeCloseTo(1.5, 9);
    expect(wing.mass).toBeCloseTo(0.25 * 1.25, 9); // 25 % more area = 25 % more mass
  });

  it('scaleMass: false keeps the mass of the part', () => {
    const drone = plane();
    const wing = resizeSurface(drone, 'wing', { chordM: 0.3, scaleMass: false });
    expect(wing.parts[partIndexByTag(wing, 'wing')]!.mass).toBeCloseTo(0.25, 9);
    expect(wing.parts[partIndexByTag(wing, 'wing')]!.size.x).toBeCloseTo(0.3, 9);
    expect(wing.surfaces[0]!.aspectRatio).toBeCloseTo(4, 9);
  });

  it('a bigger tail makes the plane more stable', () => {
    const drone = plane();
    const bigger = resizeSurface(drone, 'tail', { chordM: 0.15 });
    expect(margin(bigger)).toBeGreaterThan(margin(drone) + 0.02);
    const smaller = resizeSurface(drone, 'tail', { chordM: 0.04, spanM: 0.2 });
    expect(margin(smaller)).toBeLessThan(margin(drone));
  });

  it('the fin has its height as span and its size in y', () => {
    const drone = plane();
    const taller = resizeSurface(drone, 'fin', { spanM: 0.3 });
    expect(taller.surfaces[3]!.span).toBeCloseTo(0.3, 9);
    expect(taller.parts[partIndexByTag(taller, 'fin')]!.size.y).toBeCloseTo(0.3, 9);
  });

  it('bad sizes and unknown groups are errors', () => {
    const drone = plane();
    expect(() => resizeSurface(drone, 'wing', { spanM: 0 })).toThrow(EditError);
    expect(() => resizeSurface(drone, 'wing', { chordM: -1 })).toThrow(EditError);
    expect(() => resizeSurface(drone, 'battery', { spanM: 1 })).toThrow(/no surface fixed to the part "battery"/);
  });
});

describe('incidence, thrust and quad arm', () => {
  it('the tail incidence changes the speed of the airplane', () => {
    const drone = plane();
    const glideSpeed = (d: AirplaneDrone) => trimGlide(airplaneParamsFromDrone(d)).speed;
    const low = glideSpeed(setIncidence(drone, 'tail', -6));
    const normal = glideSpeed(drone); // -4 degrees
    const high = glideSpeed(setIncidence(drone, 'tail', -2));
    // the tail decides the angle of the whole airplane, and the angle decides the speed
    expect(Math.abs(low - normal)).toBeGreaterThan(0.5);
    expect(Math.abs(high - normal)).toBeGreaterThan(0.5);
    expect((low - normal) * (high - normal)).toBeLessThan(0); // opposite directions
    expect(setIncidence(drone, 'tail', -2).surfaces[2]!.incidenceDeg).toBe(-2);
    expect(() => setIncidence(drone, 'tail', 80)).toThrow(EditError); // outside the limits of the file
    expect(() => setIncidence(drone, 'engine', 1)).toThrow(EditError);
  });

  it('setStaticThrust changes the thrust and rejects bad values', () => {
    const drone = plane();
    expect(setStaticThrust(drone, 14).propulsion.staticThrust).toBe(14);
    expect(() => setStaticThrust(drone, 0)).toThrow(EditError);
  });

  it('setQuadArmLength moves the 4 motors and keeps the X shape', () => {
    const drone = quad();
    const bigger = setQuadArmLength(drone, 0.15);
    expect(quadParamsFromDrone(bigger).armLength).toBeCloseTo(0.15, 3);
    const positions = [1, 2, 3, 4].map((i) => bigger.parts[partIndexByTag(bigger, `motor${i}`)]!.position);
    expect(positions[0]!.x).toBeGreaterThan(0); // M1 front
    expect(positions[0]!.z).toBeLessThan(0); // left
    expect(positions[2]!.x).toBeLessThan(0); // M3 back
    expect(positions[2]!.z).toBeGreaterThan(0); // right
    expect(() => setQuadArmLength(drone, -1)).toThrow(EditError);
  });

  it('a longer arm gives more inertia (it is harder to roll)', () => {
    const drone = quad();
    const small = quadParamsFromDrone(setQuadArmLength(drone, 0.1)).inertia;
    const big = quadParamsFromDrone(setQuadArmLength(drone, 0.18)).inertia;
    expect(big.x).toBeGreaterThan(small.x);
    expect(big.y).toBeGreaterThan(small.y);
  });
});
