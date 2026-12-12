// Unit conversions. The physics always runs in SI units (kg, m, m/s, rad):
// these functions are only used to SHOW values on the screen.
export const LB_PER_KG = 2.20462;
export const FT_PER_M = 3.28084;
export const KMH_PER_MS = 3.6;
export const MPH_PER_MS = 2.23694;

export const kgToLb = (kg: number): number => kg * LB_PER_KG;
export const lbToKg = (lb: number): number => lb / LB_PER_KG;
export const metersToFeet = (m: number): number => m * FT_PER_M;
export const feetToMeters = (ft: number): number => ft / FT_PER_M;
export const msToKmh = (ms: number): number => ms * KMH_PER_MS;
export const msToMph = (ms: number): number => ms * MPH_PER_MS;
export const radToDeg = (rad: number): number => (rad * 180) / Math.PI;