import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  AttitudeController,
  createRacingGains,
  orientationError,
  targetOrientation,
} from '../src/control/attitude';
import { mix } from '../src/control/mixer';
import { createRacingMotor } from '../src/physics/motors';
import { createRacingQuad, hoverSpeed } from '../src/physics/quadcopter';
import { bodyToWorld, quatFromAxisAngle } from '../src/physics/rotation';
import { createVehicle, stepVehicle, type Vehicle } from '../src/physics/vehicle';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';

const quad = createRacingQuad();
const motor = createRacingMotor();
const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);
const DEG = Math.PI / 180;

interface FlightOptions {
  start?: Quaternion;
  omega?: Vector3;
  onStep?: (vehicle: Vehicle, time: number) => void;
}

// Closed loop: controller -> mixer -> motors (with delay) -> quad body.
// The throttle is fixed at the hover thrust.
function fly(
  target: Quaternion,
  seconds: number,
  options: FlightOptions = {},
): Vehicle {
  const controller = new AttitudeController(createRacingGains(), quad.inertia);
  let vehicle = createVehicle(hoverSpeed(quad));
  vehicle.state.orientation = options.start ? options.start.clone() : new Quaternion();
  vehicle.state.omega = options.omega ? options.omega.clone() : new Vector3();

  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 1; i <= steps; i++) {
    const torque = controller.update(
      vehicle.state.orientation,
      vehicle.state.omega,
      target,
      PHYSICS_DT,
    );
    const targets = mix(quad, { thrust: quad.mass * GRAVITY, torque });
    vehicle = stepVehicle(quad, motor, vehicle, targets, PHYSICS_DT);
    options.onStep?.(vehicle, i * PHYSICS_DT);
  }
  return vehicle;
}

// Angle (in degrees) between the quad "up" axis and the world vertical.
function tiltDegrees(vehicle: Vehicle): number {
  const up = bodyToWorld(vehicle.state.orientation, Y);
  return Math.acos(Math.min(1, up.y)) / DEG;
}

describe('orientation error', () => {
  it('is zero when the quad is already at the target', () => {
    const q = targetOrientation(0.3, -0.2, 1);
    expect(orientationError(q, q).length()).toBeCloseTo(0, 9);
  });

  it('is the rotation needed, seen from the body: roll 30° gives (30°, 0, 0)', () => {
    const error = orientationError(new Quaternion(), targetOrientation(30 * DEG, 0, 0));
    expect(error.x).toBeCloseTo(30 * DEG, 9);
    expect(error.y).toBeCloseTo(0, 9);
    expect(error.z).toBeCloseTo(0, 9);
  });

  it('takes the shortest way: a yaw of 350° is an error of -10°', () => {
    const error = orientationError(new Quaternion(), targetOrientation(0, 0, 350 * DEG));
    expect(error.y).toBeCloseTo(-10 * DEG, 9);
  });
});

describe('attitude controller (angle mode)', () => {
  it('levels itself from a 30° bank', () => {
    const start = quatFromAxisAngle(X, 30 * DEG);
    const end = fly(new Quaternion(), 1.5, { start });
    expect(tiltDegrees(end)).toBeLessThan(1);
    expect(end.state.omega.length()).toBeLessThan(0.1);
  });

  it('recovers from a violent spin kick (4, -3, 5 rad/s)', () => {
    const end = fly(new Quaternion(), 2, { omega: new Vector3(4, -3, 5) });
    expect(tiltDegrees(end)).toBeLessThan(1);
    expect(end.state.omega.length()).toBeLessThan(0.1);
  });

  it('follows a commanded roll of 20° (bank to the right)', () => {
    const end = fly(targetOrientation(20 * DEG, 0, 0), 1.5);
    const up = bodyToWorld(end.state.orientation, Y);
    expect(up.z).toBeCloseTo(Math.sin(20 * DEG), 2);
    expect(up.x).toBeCloseTo(0, 2);
  });

  it('follows a commanded pitch of -15° (nose down, tilted forward)', () => {
    const end = fly(targetOrientation(0, -15 * DEG, 0), 1.5);
    const up = bodyToWorld(end.state.orientation, Y);
    expect(up.x).toBeCloseTo(Math.sin(15 * DEG), 2);
    expect(up.z).toBeCloseTo(0, 2);
  });

  it('follows a yaw command: turning 90° sends the nose from +x to -z', () => {
    const end = fly(targetOrientation(0, 0, 90 * DEG), 3);
    const nose = bodyToWorld(end.state.orientation, X);
    expect(nose.x).toBeCloseTo(0, 1);
    expect(nose.z).toBeCloseTo(-1, 1);
  });

  it('turns the short way: a yaw command of 350° never swings through 180°', () => {
    let minNoseX = 1;
    const end = fly(targetOrientation(0, 0, 350 * DEG), 3, {
      onStep: (vehicle) => {
        minNoseX = Math.min(minNoseX, bodyToWorld(vehicle.state.orientation, X).x);
      },
    });
    expect(minNoseX).toBeGreaterThan(0.9); // always facing roughly forward
    const nose = bodyToWorld(end.state.orientation, X);
    expect(nose.x).toBeCloseTo(Math.cos(10 * DEG), 1);
    expect(nose.z).toBeCloseTo(Math.sin(10 * DEG), 1);
  });

  it('to fly to the right it tilts to the right: a 10° roll accelerates it sideways', () => {
    const end = fly(targetOrientation(10 * DEG, 0, 0), 1);
    expect(end.state.velocity.z).toBeGreaterThan(0.5);
    expect(Math.abs(end.state.velocity.x)).toBeLessThan(0.05);
  });
});