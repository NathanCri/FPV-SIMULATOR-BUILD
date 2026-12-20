// Acro ("rate") mode: the stick does not ask for an ANGLE, it asks for how FAST the
// drone turns. Centered stick = it stops turning (and stays tilted). Full stick
// = a flip in about half a second.
//
// Each axis has a curve from the stick (-1..1) to a rate (rad/s):
//   rate = center * s + (max - center) * s^3
// "center" is the sensitivity near the middle of the stick (fine movements, like the
// 90 degree dive) and "max" is the rate at full stick (flips). The cube keeps the
// middle of the stick gentle and gives everything that is left at the end.
export interface RateAxis {
  center: number; // rad/s per unit of stick, near the middle
  max: number; // rad/s at full stick
}

export interface RateProfile {
  name: string;
  roll: RateAxis;
  pitch: RateAxis;
  yaw: RateAxis;
}

const DEG = Math.PI / 180;

function axis(centerDeg: number, maxDeg: number): RateAxis {
  return { center: centerDeg * DEG, max: maxDeg * DEG };
}

export const RATE_PROFILES: readonly RateProfile[] = [
  { name: 'smooth', roll: axis(100, 350), pitch: axis(100, 350), yaw: axis(80, 250) },
  { name: 'freestyle', roll: axis(200, 700), pitch: axis(200, 700), yaw: axis(150, 450) },
  { name: 'race', roll: axis(250, 900), pitch: axis(250, 900), yaw: axis(200, 600) },
];

export const DEFAULT_RATE_PROFILE = 1;

// Stick (-1..1) -> rate (rad/s)
export function stickToRate(rateAxis: RateAxis, stick: number): number {
  const s = Math.min(Math.max(stick, -1), 1);
  return rateAxis.center * s + (rateAxis.max - rateAxis.center) * s ** 3;
}
