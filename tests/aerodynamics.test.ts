import { describe, it, expect } from 'vitest';
import {
  createTrainerAirfoil,
  dragCoefficient,
  dynamicPressure,
  finiteWingLiftSlope,
  liftCoefficient,
  wingForces,
} from '../src/physics/aerodynamics';

const DEG = Math.PI / 180;
const wing = createTrainerAirfoil(6);

describe('dynamic pressure', () => {
  it('is 1/2 * rho * v^2 (at 20 m/s: 0.5 * 1.225 * 400 = 245 Pa)', () => {
    expect(dynamicPressure(20)).toBeCloseTo(245, 9);
  });

  it('grows with the square of the speed', () => {
    expect(dynamicPressure(40) / dynamicPressure(20)).toBeCloseTo(4, 9);
  });
});

describe('lift coefficient', () => {
  it('is zero at alpha = 0 for a symmetric wing', () => {
    expect(liftCoefficient(wing, 0)).toBeCloseTo(0, 9);
  });

  it('follows the linear slope at small angles', () => {
    const alpha = 3 * DEG;
    expect(liftCoefficient(wing, alpha)).toBeCloseTo(wing.clAlpha * alpha, 2);
  });

  it('is odd: the same lift pointing down for negative alpha', () => {
    expect(liftCoefficient(wing, -8 * DEG)).toBeCloseTo(-liftCoefficient(wing, 8 * DEG), 9);
  });

  it('a longer wing has a steeper slope, but never more than 2*pi', () => {
    expect(finiteWingLiftSlope(10)).toBeGreaterThan(finiteWingLiftSlope(4));
    expect(finiteWingLiftSlope(1000)).toBeLessThan(2 * Math.PI);
    expect(finiteWingLiftSlope(1000)).toBeGreaterThan(6);
  });

  it('stalls: the maximum lift is near the stall angle and then it drops', () => {
    // only the first peak: far after the stall the flat plate gives some lift again
    let best = 0;
    let bestAlpha = 0;
    for (let degrees = 0; degrees <= 25; degrees += 0.1) {
      const cl = liftCoefficient(wing, degrees * DEG);
      if (cl > best) {
        best = cl;
        bestAlpha = degrees;
      }
    }
    expect(bestAlpha).toBeGreaterThan(10);
    expect(bestAlpha).toBeLessThan(18);
    // just after the stall the wing loses a lot of lift
    expect(liftCoefficient(wing, 20 * DEG)).toBeLessThan(best * 0.85);
  });

  it('is continuous: no jump anywhere (smooth stall)', () => {
    let previous = liftCoefficient(wing, -90 * DEG);
    for (let degrees = -89.9; degrees <= 90; degrees += 0.1) {
      const cl = liftCoefficient(wing, degrees * DEG);
      expect(Math.abs(cl - previous)).toBeLessThan(0.1);
      previous = cl;
    }
  });

  it('is zero when the wing is perpendicular to the airflow (alpha = 90 deg)', () => {
    expect(liftCoefficient(wing, 90 * DEG)).toBeCloseTo(0, 6);
  });
});

describe('drag coefficient', () => {
  it('is the parasite drag at alpha = 0', () => {
    expect(dragCoefficient(wing, 0)).toBeCloseTo(wing.cdParasite, 4);
  });

  it('is even: the same for positive and negative alpha', () => {
    expect(dragCoefficient(wing, 7 * DEG)).toBeCloseTo(dragCoefficient(wing, -7 * DEG), 9);
  });

  it('grows with the square of the lift (induced drag)', () => {
    const extra4 = dragCoefficient(wing, 4 * DEG) - wing.cdParasite;
    const extra8 = dragCoefficient(wing, 8 * DEG) - wing.cdParasite;
    expect(extra8 / extra4).toBeCloseTo(4, 1);
  });

  it('is about 2 for a flat plate facing the wind (alpha = 90 deg)', () => {
    expect(dragCoefficient(wing, 90 * DEG)).toBeCloseTo(2, 3);
  });

  it('increases a lot after the stall', () => {
    expect(dragCoefficient(wing, 30 * DEG)).toBeGreaterThan(5 * dragCoefficient(wing, 5 * DEG));
  });
});

describe('wing forces', () => {
  it('lift = q * S * CL (a 0.5 m^2 wing at 20 m/s and 5 deg)', () => {
    const forces = wingForces(wing, 0.5, 20, 5 * DEG);
    expect(forces.lift).toBeCloseTo(245 * 0.5 * liftCoefficient(wing, 5 * DEG), 9);
    expect(forces.drag).toBeCloseTo(245 * 0.5 * dragCoefficient(wing, 5 * DEG), 9);
  });

  it('doubling the speed gives 4x the lift', () => {
    const slow = wingForces(wing, 0.5, 10, 5 * DEG).lift;
    const fast = wingForces(wing, 0.5, 20, 5 * DEG).lift;
    expect(fast / slow).toBeCloseTo(4, 9);
  });

  it('there is no force without airflow', () => {
    const forces = wingForces(wing, 0.5, 0, 5 * DEG);
    expect(forces.lift).toBe(0);
    expect(forces.drag).toBe(0);
  });
});
