import { describe, it, expect } from 'vitest';
import { graphRange, valueToY } from '../src/telemetry/graphRange';

describe('graph range', () => {
  it('has a margin around the values', () => {
    const range = graphRange([0, 10], 1);
    expect(range.min).toBeCloseTo(-1, 9);
    expect(range.max).toBeCloseTo(11, 9);
  });

  it('is never smaller than the minimum span, and stays centered', () => {
    const range = graphRange([5, 5, 5], 2);
    expect(range.max - range.min).toBeCloseTo(2, 9);
    expect((range.min + range.max) / 2).toBeCloseTo(5, 9);
  });

  it('has a valid range when there are no values', () => {
    const range = graphRange([], 3);
    expect(range.max - range.min).toBeCloseTo(3, 9);
  });
});

describe('value to y', () => {
  it('maps the maximum to the top and the minimum to the bottom', () => {
    const range = { min: 0, max: 10 };
    expect(valueToY(10, range, 20, 100)).toBeCloseTo(20, 9);
    expect(valueToY(0, range, 20, 100)).toBeCloseTo(120, 9);
    expect(valueToY(5, range, 20, 100)).toBeCloseTo(70, 9);
  });
});
