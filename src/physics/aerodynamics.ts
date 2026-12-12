import { AIR_DENSITY } from './constants';

// Aerodynamics of a wing, in SI units (m, m/s, N, rad).
//
// The wing is described by lift and drag COEFFICIENTS that depend on the
// angle of attack (alpha): the angle between the wing chord and the airflow.
// Real force = coefficient * dynamic pressure * wing area.
//
// Model (Beard & McLain, "Small Unmanned Aircraft"): at small angles the wing
// follows the linear theory (lift grows with alpha). Above the stall angle the
// flow separates and the wing behaves like a flat plate. A smooth blend
// between the two makes the stall appear without a jump.

export interface AirfoilParams {
  cl0: number; // lift coefficient at alpha = 0 (0 for a symmetric wing)
  clAlpha: number; // slope of lift coefficient, 1/rad (about 2*pi for a long wing)
  stallAngle: number; // rad, where the linear lift model stops being valid
  blendSharpness: number; // how abrupt the stall is (larger = more abrupt)
  cdParasite: number; // drag coefficient of a wing that gives no lift
  aspectRatio: number; // span^2 / area
  oswald: number; // span efficiency, 1 = ideal elliptical wing
}

// Lift slope of a finite wing: shorter wings give less lift per radian.
export function finiteWingLiftSlope(aspectRatio: number): number {
  return (Math.PI * aspectRatio) / (1 + Math.sqrt(1 + (aspectRatio / 2) ** 2));
}

// A simple symmetric wing like a small trainer model plane.
export function createTrainerAirfoil(aspectRatio = 6): AirfoilParams {
  return {
    cl0: 0,
    clAlpha: finiteWingLiftSlope(aspectRatio),
    stallAngle: (15 * Math.PI) / 180,
    blendSharpness: 40,
    cdParasite: 0.03,
    aspectRatio,
    oswald: 0.9,
  };
}

// q = 1/2 * rho * v^2, in Pa. It is the "pressure" of the moving air.
export function dynamicPressure(speed: number, density = AIR_DENSITY): number {
  return 0.5 * density * speed * speed;
}

// 0 below the stall angle, 1 well above it (symmetric for negative alpha).
function stallBlend(airfoil: AirfoilParams, alpha: number): number {
  const m = airfoil.blendSharpness;
  const a0 = airfoil.stallAngle;
  const up = Math.exp(-m * (alpha - a0));
  const down = Math.exp(m * (alpha + a0));
  return (1 + up + down) / ((1 + up) * (1 + down));
}

export function liftCoefficient(airfoil: AirfoilParams, alpha: number): number {
  const linear = airfoil.cl0 + airfoil.clAlpha * alpha;
  const flatPlate = 2 * Math.sin(alpha) * Math.cos(alpha);
  const blend = stallBlend(airfoil, alpha);
  return (1 - blend) * linear + blend * flatPlate;
}

export function dragCoefficient(airfoil: AirfoilParams, alpha: number): number {
  // Induced drag: the price of making lift with a finite wing
  const linearLift = airfoil.cl0 + airfoil.clAlpha * alpha;
  const linear =
    airfoil.cdParasite + (linearLift * linearLift) / (Math.PI * airfoil.oswald * airfoil.aspectRatio);
  const flatPlate = 2 * Math.sin(alpha) ** 2;
  const blend = stallBlend(airfoil, alpha);
  return (1 - blend) * linear + blend * flatPlate;
}

// Lift and drag forces (N) on a wing of the given area, flying at `speed`
// with angle of attack `alpha`. Lift is perpendicular to the airflow, drag is
// along it (opposite to the motion).
export function wingForces(
  airfoil: AirfoilParams,
  area: number,
  speed: number,
  alpha: number,
  density = AIR_DENSITY,
): { lift: number; drag: number } {
  const qS = dynamicPressure(speed, density) * area;
  return {
    lift: qS * liftCoefficient(airfoil, alpha),
    drag: qS * dragCoefficient(airfoil, alpha),
  };
}
