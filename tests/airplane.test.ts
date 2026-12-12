import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  aerodynamics,
  airplaneWeight,
  createAirplaneState,
  createTrainerPlane,
  panelForce,
  stepAirplane,
  trimGlide,
} from '../src/physics/airplane';
import type { AirplaneState, Panel } from '../src/physics/airplane';
import { createTrainerAirfoil, dragCoefficient, liftCoefficient, dynamicPressure } from '../src/physics/aerodynamics';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';
import { bodyToWorld } from '../src/physics/rotation';

const DEG = Math.PI / 180;
const plane = createTrainerPlane();
const NO_ROTATION = new Vector3();

// A flat panel: chord along +x, normal +y, no incidence.
function flatPanel(): Panel {
  return {
    name: 'test',
    position: new Vector3(0, 0, 0),
    chord: new Vector3(1, 0, 0),
    normal: new Vector3(0, 1, 0),
    area: 0.5,
    airfoil: createTrainerAirfoil(6),
    incidence: 0,
  };
}

// Velocity of the air relative to the airplane, with angle of attack alpha (BODY frame).
function flowAt(alpha: number, speed: number): Vector3 {
  return new Vector3(Math.cos(alpha), -Math.sin(alpha), 0).multiplyScalar(speed);
}

function bodyVelocity(state: AirplaneState): Vector3 {
  return bodyToWorld(state.orientation.clone().invert(), state.velocity);
}

function angleOfAttack(state: AirplaneState): number {
  const v = bodyVelocity(state);
  return Math.atan2(-v.y, v.x);
}

function run(state: AirplaneState, seconds: number): AirplaneState {
  let current = state;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) current = stepAirplane(plane, current, PHYSICS_DT);
  return current;
}

describe('one panel', () => {
  it('flying straight with alpha = 0 gives no lift, only parasite drag', () => {
    const panel = flatPanel();
    const { force } = panelForce(panel, new Vector3(20, 0, 0), NO_ROTATION);
    const qS = dynamicPressure(20) * panel.area;
    expect(force.y).toBeCloseTo(0, 6);
    expect(force.x).toBeCloseTo(-qS * dragCoefficient(panel.airfoil, 0), 6);
  });

  it('with the air coming from below (alpha = 5 deg) the lift is up and perpendicular to the flow', () => {
    const panel = flatPanel();
    const velocity = flowAt(5 * DEG, 20);
    const { force } = panelForce(panel, velocity, NO_ROTATION);
    const qS = dynamicPressure(20) * panel.area;
    const lift = qS * liftCoefficient(panel.airfoil, 5 * DEG);
    const drag = qS * dragCoefficient(panel.airfoil, 5 * DEG);
    expect(force.y).toBeGreaterThan(0);
    // Components along the motion (drag) and perpendicular to it (lift)
    const along = force.dot(velocity.clone().normalize());
    const across = force.length() ** 2 - along ** 2;
    expect(along).toBeCloseTo(-drag, 6);
    expect(Math.sqrt(across)).toBeCloseTo(lift, 6);
  });

  it('incidence adds to the angle of attack', () => {
    const panel = flatPanel();
    panel.incidence = 5 * DEG;
    const withIncidence = panelForce(panel, new Vector3(20, 0, 0), NO_ROTATION).force.y;
    const flat = flatPanel();
    const sameAlpha = panelForce(flat, flowAt(5 * DEG, 20), NO_ROTATION).force.y;
    expect(withIncidence).toBeGreaterThan(0);
    expect(withIncidence).toBeCloseTo(sameAlpha, 0);
  });

  it('the torque is r x F: a panel behind the center pushing up turns the nose down', () => {
    const panel = flatPanel();
    panel.position.set(-0.5, 0, 0);
    const { force, torque } = panelForce(panel, flowAt(5 * DEG, 20), NO_ROTATION);
    expect(force.y).toBeGreaterThan(0);
    expect(torque.z).toBeLessThan(0);
  });

  it('there is no force without airflow', () => {
    const { force, torque } = panelForce(flatPanel(), new Vector3(), NO_ROTATION);
    expect(force.length()).toBe(0);
    expect(torque.length()).toBe(0);
  });
});

describe('stability of the trainer plane', () => {
  const speed = 12;

  it('pitch: more angle of attack gives a nose-DOWN moment', () => {
    const low = aerodynamics(plane, flowAt(2 * DEG, speed), NO_ROTATION).torque.z;
    const high = aerodynamics(plane, flowAt(6 * DEG, speed), NO_ROTATION).torque.z;
    expect(high).toBeLessThan(low);
  });

  it('pitch damping: turning the nose up creates a nose-down moment', () => {
    const still = aerodynamics(plane, flowAt(3 * DEG, speed), NO_ROTATION).torque.z;
    const turning = aerodynamics(plane, flowAt(3 * DEG, speed), new Vector3(0, 0, 1)).torque.z;
    expect(turning).toBeLessThan(still);
  });

  it('roll damping: rolling right gives a moment that stops the roll', () => {
    const torque = aerodynamics(plane, flowAt(3 * DEG, speed), new Vector3(2, 0, 0)).torque;
    expect(torque.x).toBeLessThan(0);
  });

  it('yaw (weathervane): when the air comes from the right, the nose turns right', () => {
    // Sliding to the right: velocity has a +z part. Turning right is a NEGATIVE yaw torque.
    const velocity = new Vector3(speed, 0, 2);
    const torque = aerodynamics(plane, velocity, NO_ROTATION).torque;
    expect(torque.y).toBeLessThan(0);
  });

  it('dihedral: sliding to the right gives a roll moment to the LEFT (wings level)', () => {
    const velocity = new Vector3(speed, -0.6, 2);
    const torque = aerodynamics(plane, velocity, NO_ROTATION).torque;
    expect(torque.x).toBeLessThan(0);
  });

  it('is symmetric: no sideways force or roll or yaw in straight flight', () => {
    const { force, torque } = aerodynamics(plane, flowAt(4 * DEG, speed), NO_ROTATION);
    expect(force.z).toBeCloseTo(0, 9);
    expect(torque.x).toBeCloseTo(0, 9);
    expect(torque.y).toBeCloseTo(0, 9);
  });
});

describe('steady glide (no motor)', () => {
  const trim = trimGlide(plane);

  it('has a reasonable angle of attack, speed and glide ratio', () => {
    expect(trim.alpha / DEG).toBeGreaterThan(0);
    expect(trim.alpha / DEG).toBeLessThan(8);
    expect(trim.speed).toBeGreaterThan(8);
    expect(trim.speed).toBeLessThan(20);
    expect(trim.flightPathAngle).toBeLessThan(0); // without a motor it must go down
    const glideRatio = 1 / Math.tan(-trim.flightPathAngle);
    expect(glideRatio).toBeGreaterThan(4);
    expect(glideRatio).toBeLessThan(20);
  });

  it('the air force carries exactly the weight and there is no torque', () => {
    const velocityBody = bodyVelocity(trim.state);
    const { force, torque } = aerodynamics(plane, velocityBody, NO_ROTATION);
    const worldForce = bodyToWorld(trim.state.orientation, force);
    expect(worldForce.x).toBeCloseTo(0, 4);
    expect(worldForce.y).toBeCloseTo(airplaneWeight(plane), 4);
    expect(worldForce.z).toBeCloseTo(0, 4);
    expect(torque.length()).toBeLessThan(1e-6);
  });

  it('keeps flying steady for 10 s: same speed, same angle, constant glide ratio', () => {
    const end = run(trim.state, 10);
    expect(end.velocity.length()).toBeCloseTo(trim.speed, 1);
    expect(angleOfAttack(end) / DEG).toBeCloseTo(trim.alpha / DEG, 1);
    const drop = -end.position.y;
    const distance = end.position.x;
    expect(distance / drop).toBeCloseTo(1 / Math.tan(-trim.flightPathAngle), 1);
    expect(end.position.z).toBeCloseTo(0, 6);
  });

  it('recovers from a nose-up kick: the angle of attack comes back to the trim value', () => {
    const kicked: AirplaneState = {
      ...trim.state,
      orientation: trim.state.orientation
        .clone()
        .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), 8 * DEG)),
      omega: new Vector3(),
    };
    expect(angleOfAttack(kicked) / DEG).toBeCloseTo(trim.alpha / DEG + 8, 4);
    const later = run(kicked, 3);
    expect(Math.abs(angleOfAttack(later) - trim.alpha) / DEG).toBeLessThan(0.5);
    // and it did not stall or tumble
    expect(later.velocity.length()).toBeGreaterThan(8);
  });

  it('recovers from a nose-down kick too', () => {
    const kicked: AirplaneState = {
      ...trim.state,
      orientation: trim.state.orientation
        .clone()
        .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), -6 * DEG)),
      omega: new Vector3(),
    };
    const later = run(kicked, 3);
    expect(Math.abs(angleOfAttack(later) - trim.alpha) / DEG).toBeLessThan(0.5);
  });

  it('a sideslip turns the nose into the air (yaw stability)', () => {
    // Turn the nose 10 deg to the left of the flight direction: the air comes from the right.
    const kicked: AirplaneState = {
      ...trim.state,
      orientation: new Quaternion()
        .setFromAxisAngle(new Vector3(0, 1, 0), 10 * DEG)
        .multiply(trim.state.orientation),
      omega: new Vector3(),
    };
    const slip = (s: AirplaneState): number => {
      const v = bodyVelocity(s);
      return Math.atan2(v.z, v.x);
    };
    expect(Math.abs(slip(kicked)) / DEG).toBeGreaterThan(9);
    const later = run(kicked, 3);
    expect(Math.abs(slip(later)) / DEG).toBeLessThan(2);
  });

  it('never gains energy: gravity + kinetic energy only go down (drag takes it)', () => {
    const energy = (s: AirplaneState): number => {
      const w = s.omega;
      const rotational =
        0.5 * (plane.inertia.x * w.x ** 2 + plane.inertia.y * w.y ** 2 + plane.inertia.z * w.z ** 2);
      return (
        0.5 * plane.mass * s.velocity.lengthSq() + plane.mass * GRAVITY * s.position.y + rotational
      );
    };
    const kicked: AirplaneState = {
      ...trim.state,
      orientation: trim.state.orientation
        .clone()
        .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), 8 * DEG)),
      omega: new Vector3(),
    };
    let state = kicked;
    let previous = energy(state);
    const start = previous;
    for (let i = 0; i < 5 * 500; i++) {
      state = stepAirplane(plane, state, PHYSICS_DT);
      if (i % 50 === 0) {
        const now = energy(state);
        expect(now).toBeLessThanOrEqual(previous + 1e-3);
        previous = now;
      }
    }
    expect(previous).toBeLessThan(start);
  });
});

describe('free fall of the airplane', () => {
  it('a plane with no speed starts to fall like anything else (about g)', () => {
    const state = createAirplaneState();
    const next = stepAirplane(plane, state, PHYSICS_DT);
    expect(next.velocity.y).toBeCloseTo(-GRAVITY * PHYSICS_DT, 9);
  });
});
