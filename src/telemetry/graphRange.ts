// Helpers to draw a graph: which values fit in it, and where a value goes.
export interface Range {
  min: number;
  max: number;
}

// The range of a graph for some values. It is never smaller than `minSpan`
// (so that a flat line does not zoom into noise) and has a little margin.
export function graphRange(values: readonly number[], minSpan: number): Range {
  if (values.length === 0) return { min: 0, max: minSpan };
  let min = Math.min(...values);
  let max = Math.max(...values);
  const margin = (max - min) * 0.1;
  min -= margin;
  max += margin;
  const missing = minSpan - (max - min);
  if (missing > 0) {
    min -= missing / 2;
    max += missing / 2;
  }
  return { min, max };
}

// Position of a value on a vertical axis: `top` for the maximum of the range
// and `top + height` for the minimum (screen y grows downward).
export function valueToY(value: number, range: Range, top: number, height: number): number {
  const fraction = (value - range.min) / (range.max - range.min);
  return top + height * (1 - fraction);
}
