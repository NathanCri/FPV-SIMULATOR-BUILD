import { massProperties } from './massProperties';
import type { Part } from './massProperties';
import { kgToLb } from '../units';

// A table of the parts for the screen: the mass of each one in kg and in lb,
// the share of the total, and where the center of mass is.
const NAME_WIDTH = 28;

export function partsReport(parts: readonly Part[]): string[] {
  const { mass, centerOfMass } = massProperties(parts);
  const row = (name: string, kg: number, percent: number): string =>
    `${name.slice(0, NAME_WIDTH).padEnd(NAME_WIDTH)} ${kg.toFixed(3).padStart(6)} ${kgToLb(kg).toFixed(3).padStart(6)} ${percent.toFixed(1).padStart(5)}`;

  const lines = [`${'Part'.padEnd(NAME_WIDTH)} ${'kg'.padStart(6)} ${'lb'.padStart(6)} ${'%'.padStart(5)}`];
  for (const part of parts) lines.push(row(part.name, part.mass, (100 * part.mass) / mass));
  lines.push(row('TOTAL', mass, 100));
  // + 0 turns -0 into 0, so a tiny negative number does not show as "-0.000"
  const at = (value: number): string => {
    const rounded = Math.round(value * 1000) / 1000 + 0;
    return (rounded >= 0 ? '+' : '') + rounded.toFixed(3);
  };
  lines.push(`Center of mass (m): x ${at(centerOfMass.x)}  y ${at(centerOfMass.y)}  z ${at(centerOfMass.z)}`);
  return lines;
}
