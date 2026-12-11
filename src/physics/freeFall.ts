import { GRAVITY } from './constants';

// Vertical motion only. y = height (m), vy = vertical speed (m/s, up is positive).
export interface FallState {
  y: number;
  vy: number;
}

// Semi-implicit Euler: update the speed first, then the position with the new speed.
export function stepFreeFall(state: FallState, dt: number): FallState {
  const vy = state.vy - GRAVITY * dt;
  const y = state.y + vy * dt;
  return { y, vy };
}