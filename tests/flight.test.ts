import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import { FlightController } from '../src/control/flightController';
import { createRacingMotor } from '../src/physics/motors';
import { createRacingQuad, withAirDrag } from '../src/physics/quadcopter';
import { GROUND_CLEARANCE, applyGround } from '../src/physics/ground';
import { bodyToWorld } from '../src/physics/rotation';
import { createVehicle, stepVehicle, type Vehicle } from '../src/physics/vehicle';
import { PHYSICS_DT } from '../src/physics/constants';

const params = withAirDrag(createRacingQuad());
const motor = createRacingMotor();
const NO_KEYS: string[] = [];

interface Flight {
  vehicle: Vehicle;
  flight: FlightController;
  time: number;
}

function newFlight(): Flight {
  const vehicle = createVehicle(0);
  vehicle.state.position.y = GROUND_CLEARANCE;
  return { vehicle, flight: new FlightController(params), time: 0 };
}

// Holds the given keys for some seconds (the same flight can be continued).
function hold(f: Flight, keys: string[], seconds: number, minY = Infinity) {
  const pressed = new Set(keys);
  let lowest = minY;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) {
    const targets = f.flight.update(f.vehicle, pressed, PHYSICS_DT);
    const next = stepVehicle(params, motor, f.vehicle, targets, PHYSICS_DT);
    f.vehicle = { ...next, state: applyGround(next.state, PHYSICS_DT) };
    f.time += PHYSICS_DT;
    lowest = Math.min(lowest, f.vehicle.state.position.y);
  }
  return lowest;
}

function tiltDegrees(f: Flight): number {
  const up = bodyToWorld(f.vehicle.state.orientation, new Vector3(0, 1, 0));
  return (Math.acos(Math.min(1, up.y)) * 180) / Math.PI;
}

function heading(f: Flight): number {
  const nose = bodyToWorld(f.vehicle.state.orientation, new Vector3(1, 0, 0));
  return Math.atan2(-nose.z, nose.x); // around +y, counter-clockwise from above
}

// One second of W, then a few seconds with the throttle centered so that the
// climb dies out (the air drag slows it down).
function takeOff(f: Flight) {
  hold(f, ['KeyW'], 1);
  hold(f, NO_KEYS, 5);
}

describe('flight controller (keyboard -> motors)', () => {
  it('stays on the ground when no key is pressed', () => {
    const f = newFlight();
    hold(f, NO_KEYS, 2);
    expect(f.vehicle.state.position.y).toBeCloseTo(GROUND_CLEARANCE, 6);
  });

  it('takes off with W and then hovers with the throttle centered', () => {
    const f = newFlight();
    takeOff(f);
    expect(f.vehicle.state.position.y).toBeGreaterThan(0.5);
    const before = f.vehicle.state.position.y;
    hold(f, NO_KEYS, 2);
    expect(Math.abs(f.vehicle.state.position.y - before)).toBeLessThan(0.05);
    expect(f.vehicle.state.velocity.length()).toBeLessThan(0.05);
    expect(tiltDegrees(f)).toBeLessThan(1);
  });

  it('S makes it descend and it never goes under the ground', () => {
    const f = newFlight();
    takeOff(f);
    const high = f.vehicle.state.position.y;
    const lowest = hold(f, ['KeyS'], 6);
    expect(lowest).toBeGreaterThanOrEqual(GROUND_CLEARANCE - 1e-9);
    expect(f.vehicle.state.position.y).toBeLessThan(high);
    expect(f.vehicle.state.position.y).toBeCloseTo(GROUND_CLEARANCE, 6);
  });

  it('Arrow Up flies forward (+x) and keeps the altitude', () => {
    const f = newFlight();
    takeOff(f);
    const start = f.vehicle.state.position.clone();
    hold(f, ['ArrowUp'], 2);
    const moved = f.vehicle.state.position.clone().sub(start);
    expect(moved.x).toBeGreaterThan(1);
    expect(Math.abs(moved.z)).toBeLessThan(0.1);
    expect(Math.abs(moved.y)).toBeLessThan(0.3); // altitude assist
  });

  it('Arrow Right banks and flies to the right (+z)', () => {
    const f = newFlight();
    takeOff(f);
    const start = f.vehicle.state.position.clone();
    hold(f, ['ArrowRight'], 2);
    const moved = f.vehicle.state.position.clone().sub(start);
    expect(moved.z).toBeGreaterThan(1);
    expect(Math.abs(moved.x)).toBeLessThan(0.1);
  });

  it('when the sticks are released it levels itself and slows down', () => {
    const f = newFlight();
    takeOff(f);
    hold(f, ['ArrowUp'], 2);
    hold(f, NO_KEYS, 8);
    expect(f.vehicle.state.velocity.length()).toBeLessThan(0.1);
    expect(tiltDegrees(f)).toBeLessThan(1);
  });

  it('A turns the nose to the left (counter-clockwise seen from above)', () => {
    const f = newFlight();
    takeOff(f);
    hold(f, ['KeyA'], 1);
    hold(f, NO_KEYS, 1);
    expect(heading(f)).toBeGreaterThan(0.5);
  });

  it('D turns the nose to the right', () => {
    const f = newFlight();
    takeOff(f);
    hold(f, ['KeyD'], 1);
    hold(f, NO_KEYS, 1);
    expect(heading(f)).toBeLessThan(-0.5);
  });

  it('after a turn, forward means the new nose direction', () => {
    const f = newFlight();
    takeOff(f);
    hold(f, ['KeyA'], 0.8); // turn left, about 80 degrees
    hold(f, NO_KEYS, 1);
    const start = f.vehicle.state.position.clone();
    hold(f, ['ArrowUp'], 2);
    const moved = f.vehicle.state.position.clone().sub(start);
    const nose = bodyToWorld(f.vehicle.state.orientation, new Vector3(1, 0, 0));
    nose.y = 0;
    nose.normalize();
    expect(moved.clone().normalize().dot(nose)).toBeGreaterThan(0.9);
  });
});