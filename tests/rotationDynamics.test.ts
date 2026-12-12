import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { stepRotation, type RotationState } from '../src/physics/rigidBody';
import { bodyToWorld } from '../src/physics/rotation';
import { PHYSICS_DT } from '../src/physics/constants';

// Inertia (1, 2, 3): x = smallest axis, y = INTERMEDIATE axis, z = largest axis.
const INERTIA = new Vector3(1, 2, 3);
const NO_TORQUE = new Vector3(0, 0, 0);

// Runs a torque-free simulation and calls onStep after every step.
function simulate(
  omega0: Vector3,
  seconds: number,
  onStep: (state: RotationState, time: number) => void,
) {
  let state: RotationState = {
    orientation: new Quaternion(),
    omega: omega0.clone(),
  };
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 1; i <= steps; i++) {
    state = stepRotation(INERTIA, state, NO_TORQUE, PHYSICS_DT);
    onStep(state, i * PHYSICS_DT);
  }
}

// Kinetic energy of rotation: 1/2 * (Ixx wx² + Iyy wy² + Izz wz²)
function rotationalEnergy(omega: Vector3): number {
  return 0.5 * (INERTIA.x * omega.x ** 2 + INERTIA.y * omega.y ** 2 + INERTIA.z * omega.z ** 2);
}

// Angular momentum L = I·ω, expressed in the WORLD frame.
function angularMomentumWorld(state: RotationState): Vector3 {
  const lBody = state.omega.clone().multiply(INERTIA);
  return bodyToWorld(state.orientation, lBody);
}

describe('torque-free rotation (test 4: intermediate axis theorem)', () => {
  it('spin around the axis of SMALLEST inertia is stable', () => {
    let maxSide = 0;
    let minMain = Infinity;
    simulate(new Vector3(5, 0.01, 0.01), 20, (s) => {
      maxSide = Math.max(maxSide, Math.abs(s.omega.y), Math.abs(s.omega.z));
      minMain = Math.min(minMain, s.omega.x);
    });
    expect(maxSide).toBeLessThan(0.05); // the small wobble never grows
    expect(minMain).toBeGreaterThan(4.99);
  });

  it('spin around the axis of LARGEST inertia is stable', () => {
    let maxSide = 0;
    let minMain = Infinity;
    simulate(new Vector3(0.01, 0.01, 5), 20, (s) => {
      maxSide = Math.max(maxSide, Math.abs(s.omega.x), Math.abs(s.omega.y));
      minMain = Math.min(minMain, s.omega.z);
    });
    expect(maxSide).toBeLessThan(0.05);
    expect(minMain).toBeGreaterThan(4.99);
  });

  it('spin around the INTERMEDIATE axis is unstable: the body flips over', () => {
    let minY = Infinity;
    let firstFlip = -1;
    simulate(new Vector3(0.01, 5, 0.01), 10, (s, t) => {
      minY = Math.min(minY, s.omega.y);
      if (firstFlip < 0 && s.omega.y < 0) firstFlip = t;
    });
    expect(minY).toBeLessThan(-4.9); // omega_y went from +5 to about -5
    expect(firstFlip).toBeGreaterThan(2); // the tiny 0.01 wobble needs time to grow
    expect(firstFlip).toBeLessThan(4);
  });
});

describe('conservation laws (no torque)', () => {
  it('the rotational kinetic energy stays constant', () => {
    const omega0 = new Vector3(1, 2, 3);
    const e0 = rotationalEnergy(omega0);
    let maxError = 0;
    simulate(omega0, 5, (s) => {
      maxError = Math.max(maxError, Math.abs(rotationalEnergy(s.omega) - e0) / e0);
    });
    expect(maxError).toBeLessThan(1e-9);
  });

  it('the angular momentum, seen from the WORLD frame, stays constant', () => {
    const omega0 = new Vector3(3, -1, 2);
    const l0 = angularMomentumWorld({ orientation: new Quaternion(), omega: omega0 });
    let maxError = 0;
    simulate(omega0, 5, (s) => {
      const error = angularMomentumWorld(s).sub(l0).length() / l0.length();
      maxError = Math.max(maxError, error);
    });
    expect(maxError).toBeLessThan(1e-4);
  });
}); 