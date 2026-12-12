import type { QuadState } from './quadcopter';

// Height of the body center when the quad rests on its landing gear (m).
export const GROUND_CLEARANCE = 0.03;
// How fast the horizontal speed dies out while sliding on the ground (s).
const GROUND_FRICTION_TIME = 0.15;

// Simple ground contact: the quad cannot go below the ground, it stops falling
// and friction slows it down while it touches the ground.
export function applyGround(state: QuadState, dt: number): QuadState {
  if (state.position.y > GROUND_CLEARANCE) return state;

  const position = state.position.clone();
  position.y = GROUND_CLEARANCE;

  const velocity = state.velocity.clone();
  if (velocity.y < 0) velocity.y = 0;
  const friction = Math.exp(-dt / GROUND_FRICTION_TIME);
  velocity.x *= friction;
  velocity.z *= friction;

  return { ...state, position, velocity };
}