import { GRAVITY, AIR_DENSITY } from './constants';
import type { FallState } from './freeFall';

export interface DragBody {
  mass: number; // kg
  area: number; // m², reference area
  dragCoefficient: number; // C_D, dimensionless
}

// Speed where drag equals weight: v_t = sqrt(2 m g / (rho S C_D))
export function terminalSpeed(body: DragBody): number {
  return Math.sqrt(
    (2 * body.mass * GRAVITY) /
      (AIR_DENSITY * body.area * body.dragCoefficient),
  );
}

// Vertical fall with air drag. Drag always opposes the velocity:
// F_drag = -1/2 * rho * S * C_D * |v| * v
export function stepFallWithDrag(
  state: FallState,
  body: DragBody,
  dt: number,
): FallState {
  const dragForce =
    -0.5 * AIR_DENSITY * body.area * body.dragCoefficient *
    Math.abs(state.vy) * state.vy; // N, positive = up
  const ay = -GRAVITY + dragForce / body.mass;
  const vy = state.vy + ay * dt; // semi-implicit Euler
  const y = state.y + vy * dt;
  return { y, vy };
}