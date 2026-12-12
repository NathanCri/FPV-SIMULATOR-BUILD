import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import {
  boxInertiaTensor,
  inertiaAsymmetry,
  massProperties,
  principalMoments,
  translateParts,
} from '../src/parts/massProperties';
import type { Part } from '../src/parts/massProperties';
import { createRacingQuadParts, createTrainerPlaneParts } from '../src/parts/examples';
import { createTrainerPlane } from '../src/physics/airplane';
import { boxInertia } from '../src/physics/rigidBody';
import { kgToLb } from '../src/units';

function part(name: string, mass: number, x: number, y: number, z: number, size = 0.001): Part {
  return { name, mass, position: new Vector3(x, y, z), size: new Vector3(size, size, size) };
}

describe('box inertia', () => {
  it('is the same formula as the box we already used in the rigid body', () => {
    const tensor = boxInertiaTensor(0.6, new Vector3(0.25, 0.06, 0.25));
    const old = boxInertia(0.6, 0.25, 0.06, 0.25);
    expect(tensor.xx).toBeCloseTo(old.x, 12);
    expect(tensor.yy).toBeCloseTo(old.y, 12);
    expect(tensor.zz).toBeCloseTo(old.z, 12);
  });
});

describe('mass properties', () => {
  it('one part: its mass, its place, its own box inertia', () => {
    const single: Part = {
      name: 'block',
      mass: 2,
      position: new Vector3(3, 1, -2),
      size: new Vector3(0.4, 0.2, 0.1),
    };
    const result = massProperties([single]);
    expect(result.mass).toBe(2);
    expect(result.centerOfMass.distanceTo(single.position)).toBeCloseTo(0, 12);
    const own = boxInertiaTensor(2, single.size);
    expect(result.inertia.xx).toBeCloseTo(own.xx, 12);
    expect(result.inertia.yy).toBeCloseTo(own.yy, 12);
    expect(result.inertia.zz).toBeCloseTo(own.zz, 12);
    expect(result.inertia.xy).toBeCloseTo(0, 12);
  });

  it('the total mass is the sum of the parts', () => {
    const result = massProperties([part('a', 0.1, 0, 0, 0), part('b', 0.25, 1, 0, 0), part('c', 0.05, 0, 1, 0)]);
    expect(result.mass).toBeCloseTo(0.4, 12);
  });

  it('the center of mass is the average of the places, weighted by the mass', () => {
    // 1 kg at x = 0 and 3 kg at x = 4: it balances at x = 3
    const result = massProperties([part('light', 1, 0, 0, 0), part('heavy', 3, 4, 0, 0)]);
    expect(result.centerOfMass.x).toBeCloseTo(3, 12);
    expect(result.centerOfMass.y).toBeCloseTo(0, 12);
  });

  it('two equal masses 1 m from the center: parallel axis theorem (I = m * d^2 each)', () => {
    const result = massProperties([part('front', 0.5, 1, 0, 0), part('back', 0.5, -1, 0, 0)]);
    expect(result.centerOfMass.length()).toBeCloseTo(0, 12);
    // they are on the x axis: no resistance to roll, 2 * 0.5 * 1² to pitch and to yaw
    expect(result.inertia.xx).toBeCloseTo(0, 6);
    expect(result.inertia.yy).toBeCloseTo(1, 6);
    expect(result.inertia.zz).toBeCloseTo(1, 6);
  });

  it('the inertia is around the center of mass, not around the origin of the design', () => {
    // The same two parts, put far from the origin: the inertia must not change
    const near = massProperties([part('front', 0.5, 1, 0, 0), part('back', 0.5, -1, 0, 0)]);
    const far = massProperties([part('front', 0.5, 101, 7, -3), part('back', 0.5, 99, 7, -3)]);
    expect(far.inertia.yy).toBeCloseTo(near.inertia.yy, 6);
    expect(far.inertia.zz).toBeCloseTo(near.inertia.zz, 6);
    expect(far.inertia.xx).toBeCloseTo(near.inertia.xx, 6);
    expect(far.centerOfMass.x).toBeCloseTo(100, 9);
  });

  it('moving all the parts together moves the center of mass and nothing else', () => {
    const parts = createTrainerPlaneParts();
    const original = massProperties(parts);
    const offset = new Vector3(0.3, -0.1, 0.05);
    const moved = massProperties(translateParts(parts, offset));
    expect(moved.mass).toBeCloseTo(original.mass, 12);
    expect(moved.centerOfMass.distanceTo(original.centerOfMass.clone().add(offset))).toBeCloseTo(0, 9);
    expect(moved.inertia.xx).toBeCloseTo(original.inertia.xx, 9);
    expect(moved.inertia.yy).toBeCloseTo(original.inertia.yy, 9);
    expect(moved.inertia.zz).toBeCloseTo(original.inertia.zz, 9);
  });

  it('does not depend on the order of the parts', () => {
    const parts = createRacingQuadParts();
    const a = massProperties(parts);
    const b = massProperties([...parts].reverse());
    expect(b.mass).toBeCloseTo(a.mass, 12);
    expect(b.inertia.yy).toBeCloseTo(a.inertia.yy, 12);
    expect(b.centerOfMass.distanceTo(a.centerOfMass)).toBeCloseTo(0, 12);
  });

  it('a symmetric design (left/right) has no product of inertia with z', () => {
    const result = massProperties(createTrainerPlaneParts());
    expect(result.centerOfMass.z).toBeCloseTo(0, 12);
    expect(result.inertia.xz).toBeCloseTo(0, 12);
    expect(result.inertia.yz).toBeCloseTo(0, 12);
  });

  it('parts on a diagonal give a product of inertia, and the asymmetry shows it', () => {
    const result = massProperties([part('a', 1, 1, 1, 0), part('b', 1, -1, -1, 0)]);
    expect(result.inertia.xy).toBeCloseTo(-2, 9); // -Σ m x y
    expect(inertiaAsymmetry(result)).toBeGreaterThan(0.2);
    const balanced = massProperties([part('a', 1, 1, 0, 0), part('b', 1, -1, 0, 0)]);
    expect(inertiaAsymmetry(balanced)).toBeCloseTo(0, 9);
  });

  it('the principal moments are the diagonal: x = roll, y = yaw, z = pitch', () => {
    const result = massProperties(createRacingQuadParts());
    const moments = principalMoments(result);
    expect(moments.x).toBe(result.inertia.xx);
    expect(moments.y).toBe(result.inertia.yy);
    expect(moments.z).toBe(result.inertia.zz);
  });

  it('is physically possible: no moment is bigger than the sum of the other two', () => {
    for (const parts of [createRacingQuadParts(), createTrainerPlaneParts()]) {
      const { xx, yy, zz } = massProperties(parts).inertia;
      expect(xx).toBeLessThanOrEqual(yy + zz);
      expect(yy).toBeLessThanOrEqual(xx + zz);
      expect(zz).toBeLessThanOrEqual(xx + yy);
    }
  });

  it('refuses a drone without mass', () => {
    expect(() => massProperties([])).toThrow();
    expect(() => massProperties([part('nothing', 0, 0, 0, 0)])).toThrow();
  });
});

describe('the example drones built from parts', () => {
  it('the racing quad is 0.6 kg (1.323 lb) with the center of mass near the center of the frame', () => {
    const result = massProperties(createRacingQuadParts());
    expect(result.mass).toBeCloseTo(0.6, 9);
    expect(kgToLb(result.mass)).toBeCloseTo(1.3228, 3);
    expect(Math.abs(result.centerOfMass.x)).toBeLessThan(0.005);
    expect(result.centerOfMass.z).toBeCloseTo(0, 12);
  });

  it('the racing quad turns more easily around the nose axis than around the vertical axis', () => {
    // it is flat and wide: the same shape as the box we used, but with the real parts
    const { xx, yy, zz } = massProperties(createRacingQuadParts()).inertia;
    expect(yy).toBeGreaterThan(xx);
    expect(yy).toBeGreaterThan(zz);
    expect(xx).toBeGreaterThan(0.0015);
    expect(xx).toBeLessThan(0.004);
  });

  it('the trainer is 1 kg (2.205 lb) and balances where the physics expects (the wing is 2 cm behind)', () => {
    const result = massProperties(createTrainerPlaneParts());
    expect(result.mass).toBeCloseTo(1, 9);
    expect(kgToLb(result.mass)).toBeCloseTo(2.2046, 3);
    expect(Math.abs(result.centerOfMass.x)).toBeLessThan(0.002);
    expect(result.centerOfMass.z).toBeCloseTo(0, 12);
  });

  it('the trainer inertia is close to the numbers we guessed for the airplane physics', () => {
    const guessed = createTrainerPlane().inertia;
    const { xx, zz } = massProperties(createTrainerPlaneParts()).inertia;
    expect(Math.abs(xx - guessed.x) / guessed.x).toBeLessThan(0.15); // roll
    expect(Math.abs(zz - guessed.z) / guessed.z).toBeLessThan(0.15); // pitch
  });

  it('moving the battery forward moves the center of mass forward (nose heavy)', () => {
    const parts = createTrainerPlaneParts();
    const before = massProperties(parts).centerOfMass.x;
    const forward = parts.map((p) =>
      p.name.startsWith('battery') ? { ...p, position: p.position.clone().add(new Vector3(0.1, 0, 0)) } : p,
    );
    const after = massProperties(forward).centerOfMass.x;
    // the battery is 0.19 kg of 1 kg: 0.19 * 0.1 m = 19 mm
    expect(after - before).toBeCloseTo(0.019, 9);
  });

  it('adding weight at the tail moves the center of mass backward', () => {
    const parts = createTrainerPlaneParts();
    const before = massProperties(parts).centerOfMass.x;
    const heavier = [...parts, part('ballast', 0.1, -0.6, 0, 0)];
    expect(massProperties(heavier).centerOfMass.x).toBeLessThan(before);
  });
});
