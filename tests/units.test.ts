import { describe, it, expect } from 'vitest';
import {
  feetToMeters,
  kgToLb,
  lbToKg,
  metersToFeet,
  msToKmh,
  msToMph,
  radToDeg,
} from '../src/units';

describe('unit conversions (test 6)', () => {
  it('1 kg is 2.20462 lb', () => {
    expect(kgToLb(1)).toBeCloseTo(2.20462, 6);
  });

  it('kg -> lb -> kg returns the same value', () => {
    for (const kg of [0.6, 1, 12.5, 250]) {
      expect(lbToKg(kgToLb(kg))).toBeCloseTo(kg, 12);
    }
  });

  it('the 0.6 kg racing quad weighs about 1.323 lb', () => {
    expect(kgToLb(0.6)).toBeCloseTo(1.32277, 4);
  });

  it('100 m is 328.084 ft and back', () => {
    expect(metersToFeet(100)).toBeCloseTo(328.084, 3);
    expect(feetToMeters(metersToFeet(7))).toBeCloseTo(7, 12);
  });

  it('10 m/s is 36 km/h and 22.3694 mph', () => {
    expect(msToKmh(10)).toBeCloseTo(36, 10);
    expect(msToMph(10)).toBeCloseTo(22.3694, 4);
  });

  it('pi/2 rad is 90 degrees', () => {
    expect(radToDeg(Math.PI / 2)).toBeCloseTo(90, 10);
  });
});