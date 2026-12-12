import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import {
  NO_CONTROLS,
  aerodynamics,
  airplaneWeight,
  createTrainerPlane,
  propellerThrust,
  stepAirplane,
  trimLevelFlight,
} from '../src/physics/airplane';
import type { AirplaneState, FlightControls } from '../src/physics/airplane';
import { PHYSICS_DT } from '../src/physics/constants';
import { bodyToWorld } from '../src/physics/rotation';

const DEG = Math.PI / 180;
const plane = createTrainerPlane();
const NO_ROTATION = new Vector3();
const trim = trimLevelFlight(plane);
if (!trim) throw new Error('the trainer plane must be able to fly level');
const level = trim; // (a name that TypeScript knows is not undefined)

function flowAt(alpha: number, speed: number): Vector3 {
  return new Vector3(Math.cos(alpha), -Math.sin(alpha), 0).multiplyScalar(speed);
}

function fly(state: AirplaneState, controls: FlightControls, seconds: number): AirplaneState {
  let current = state;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) current = stepAirplane(plane, current, PHYSICS_DT, controls);
  return current;
}

const holdThrottle: FlightControls = { ...NO_CONTROLS, throttle: level.throttle };

function pitchAngle(state: AirplaneState): number {
  return Math.asin(bodyToWorld(state.orientation, new Vector3(1, 0, 0)).y);
}

function rollAngle(state: AirplaneState): number {
  return Math.asin(-bodyToWorld(state.orientation, new Vector3(0, 0, 1)).y);
}

describe('propeller thrust', () => {
  const { propulsion } = plane;
  const stopped = new Vector3();

  it('at full throttle and zero speed it gives the static thrust, forward', () => {
    const { force } = propellerThrust(propulsion, stopped, 1);
    expect(force.x).toBeCloseTo(propulsion.staticThrust, 9);
    expect(force.y).toBe(0);
  });

  it('with the throttle at 0 there is no thrust', () => {
    expect(propellerThrust(propulsion, new Vector3(10, 0, 0), 0).force.length()).toBe(0);
  });

  it('half throttle gives a quarter of the static thrust (thrust ~ rpm squared)', () => {
    const { force } = propellerThrust(propulsion, stopped, 0.5);
    expect(force.x).toBeCloseTo(propulsion.staticThrust / 4, 9);
  });

  it('the thrust drops with the airspeed and is zero at the zero-thrust speed', () => {
    const slow = propellerThrust(propulsion, new Vector3(5, 0, 0), 1).force.x;
    const fast = propellerThrust(propulsion, new Vector3(15, 0, 0), 1).force.x;
    expect(fast).toBeLessThan(slow);
    expect(propellerThrust(propulsion, new Vector3(propulsion.zeroThrustSpeed, 0, 0), 1).force.x).toBeCloseTo(0, 9);
  });

  it('the propeller never pulls backwards, even faster than its limit', () => {
    expect(propellerThrust(propulsion, new Vector3(60, 0, 0), 1).force.x).toBe(0);
  });

  it('a throttle outside 0..1 is limited', () => {
    expect(propellerThrust(propulsion, stopped, 5).force.x).toBeCloseTo(propulsion.staticThrust, 9);
    expect(propellerThrust(propulsion, stopped, -1).force.x).toBe(0);
  });

  it('a thrust line through the center gives no torque; a line above it pushes the nose down', () => {
    expect(propellerThrust(propulsion, stopped, 1).torque.length()).toBeCloseTo(0, 9);
    const high = { ...propulsion, position: new Vector3(0.4, 0.05, 0) };
    expect(propellerThrust(high, stopped, 1).torque.z).toBeLessThan(0);
  });
});

describe('control surfaces (the signs)', () => {
  const air = flowAt(level.alpha, level.speed);
  const neutral = aerodynamics(plane, air, NO_ROTATION, NO_CONTROLS).torque;

  it('elevator +1 (stick back) turns the nose UP, -1 turns it down', () => {
    const back = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, elevator: 1 }).torque;
    const forward = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, elevator: -1 }).torque;
    expect(back.z).toBeGreaterThan(neutral.z);
    expect(forward.z).toBeLessThan(neutral.z);
  });

  it('aileron +1 rolls to the RIGHT (positive torque around the nose axis), only roll', () => {
    const right = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, aileron: 1 });
    expect(right.torque.x).toBeGreaterThan(0.1);
    // one wing gains lift and the other loses it: the total changes less than 2%
    const reference = aerodynamics(plane, air, NO_ROTATION, NO_CONTROLS);
    expect(Math.abs(right.force.y - reference.force.y)).toBeLessThan(0.02 * reference.force.y);
  });

  it('rudder +1 turns the nose to the RIGHT (negative torque around the vertical axis)', () => {
    const right = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, rudder: 1 }).torque;
    expect(right.y).toBeLessThan(-0.1);
  });

  it('the inputs are limited to -1..1', () => {
    const full = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, elevator: 1 }).torque.z;
    const huge = aerodynamics(plane, air, NO_ROTATION, { ...NO_CONTROLS, elevator: 9 }).torque.z;
    expect(huge).toBeCloseTo(full, 9);
  });

  it('with the controls centered, the old glide behaviour does not change', () => {
    const withDefault = aerodynamics(plane, air, NO_ROTATION);
    expect(withDefault.torque.z).toBeCloseTo(neutral.z, 12);
  });
});

describe('level flight', () => {
  it('exists, at a throttle between 0 and 1, close to the glide speed', () => {
    expect(level.throttle).toBeGreaterThan(0.1);
    expect(level.throttle).toBeLessThan(1);
    expect(level.speed).toBeGreaterThan(8);
    expect(level.speed).toBeLessThan(20);
  });

  it('all the forces cancel: air + thrust + weight = 0, no torque', () => {
    const air = flowAt(level.alpha, level.speed);
    const aero = aerodynamics(plane, air, NO_ROTATION);
    const thrust = propellerThrust(plane.propulsion, air, level.throttle);
    const total = bodyToWorld(level.state.orientation, aero.force.clone().add(thrust.force));
    expect(total.x).toBeCloseTo(0, 6);
    expect(total.y).toBeCloseTo(airplaneWeight(plane), 6);
    expect(total.z).toBeCloseTo(0, 6);
    expect(aero.torque.clone().add(thrust.torque).length()).toBeLessThan(1e-6);
  });

  it('holds the altitude and the speed for 10 s with the controls centered', () => {
    const end = fly(level.state, holdThrottle, 10);
    expect(Math.abs(end.position.y)).toBeLessThan(0.05);
    expect(end.velocity.length()).toBeCloseTo(level.speed, 1);
    expect(end.position.x).toBeCloseTo(level.speed * 10, 0);
  });
});

describe('flying with the controls', () => {
  it('throttle at 0: the airplane starts to go down', () => {
    const end = fly(level.state, { ...holdThrottle, throttle: 0 }, 3);
    expect(end.position.y).toBeLessThan(-1);
  });

  it('full throttle: the airplane climbs', () => {
    const end = fly(level.state, { ...holdThrottle, throttle: 1 }, 3);
    expect(end.position.y).toBeGreaterThan(5);
  });

  it('pulling the stick back raises the nose, pushing it lowers the nose', () => {
    const up = fly(level.state, { ...holdThrottle, elevator: 0.5 }, 0.5);
    const down = fly(level.state, { ...holdThrottle, elevator: -0.5 }, 0.5);
    expect(pitchAngle(up)).toBeGreaterThan(level.alpha + 2 * DEG);
    expect(pitchAngle(down)).toBeLessThan(level.alpha - 2 * DEG);
  });

  it('stick to the right: the right side goes down, at a believable roll rate', () => {
    const end = fly(level.state, { ...holdThrottle, aileron: 1 }, 0.4);
    expect(rollAngle(end)).toBeGreaterThan(10 * DEG);
    expect(end.omega.x).toBeGreaterThan(1);
    expect(end.omega.x).toBeLessThan(8); // below about 460 deg/s
  });

  it('stick to the left rolls the other way, the same amount (symmetric airplane)', () => {
    const right = fly(level.state, { ...holdThrottle, aileron: 1 }, 0.4);
    const left = fly(level.state, { ...holdThrottle, aileron: -1 }, 0.4);
    expect(rollAngle(left)).toBeCloseTo(-rollAngle(right), 4);
  });

  it('right pedal: the nose points to the right of the flight direction (the air comes from the left)', () => {
    const end = fly(level.state, { ...holdThrottle, rudder: 1 }, 0.5);
    const velocityBody = bodyToWorld(end.orientation.clone().invert(), end.velocity);
    // The nose is to the right of the velocity: the velocity is to the LEFT of the nose (-z)
    expect(Math.atan2(velocityBody.z, velocityBody.x)).toBeLessThan(-2 * DEG);
  });

  it('full back stick with the motor off brings the wing close to the stall (angle of attack above 10 deg)', () => {
    // The wing has 3 deg of incidence, so 10 deg of the body is 13 deg at the wing,
    // where the lift stops growing (see the stall angle in the aerodynamics).
    let state = level.state;
    let maxAlpha = 0;
    const controls: FlightControls = { ...NO_CONTROLS, elevator: 1 };
    for (let i = 0; i < 4 * 500; i++) {
      state = stepAirplane(plane, state, PHYSICS_DT, controls);
      const v = bodyToWorld(state.orientation.clone().invert(), state.velocity);
      maxAlpha = Math.max(maxAlpha, Math.atan2(-v.y, v.x));
    }
    expect(maxAlpha).toBeGreaterThan(10 * DEG);
  });
});
