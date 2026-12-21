import { Quaternion, Vector3 } from 'three';
import { GRAVITY } from './constants';
import { boxInertia, stepRotation } from './rigidBody';
import { bodyToWorld } from './rotation';
import { rotorGroundGains } from './groundEffect';
import { NO_WIND } from './wind';
import { inflowGain } from './propellerInflow';

export interface QuadParams {
  mass: number; // kg
  inertia: Vector3; // kg·m², principal moments (x, y, z) in the BODY frame
  armLength: number; // m, distance from the center to each motor
  thrustCoeff: number; // kT: thrust = kT * w² (N per (rad/s)²)
  torqueCoeff: number; // kQ: reaction torque = kQ * w² (N·m per (rad/s)²)
  // Where each motor is, relative to the center of mass, in the BODY frame (m).
  // If missing, the motors are in the perfect X shape around the center of mass
  // (armLength). A quad built from parts has the real positions: a battery that is
  // not in the middle moves the center of mass away from the middle of the motors.
  motorPositions?: readonly Vector3[];
  linearDrag?: number; // N per (m/s): air drag proportional to the speed (rotors)
  quadraticDrag?: number; // N per (m/s)²: air drag proportional to the speed squared
  propellerRadius?: number; // m, for the ground effect (default: 5 inch propellers)
  propellerPitch?: number; // m, the thrust falls with the air speed along the propeller axis (missing: it does not)
  groundEffect?: boolean; // false turns the ground effect off (default: on)
}

// X configuration, seen from above (+x forward, +z right):
//
//     M1 front-left     M2 front-right
//     M4 back-left      M3 back-right
//
// (x, z) are the signs of the motor position on each axis.
// reactionSign: sign of the reaction torque the motor applies on the body
// around +y. Neighbors spin in opposite directions; diagonals spin the same way.
export const MOTORS = [
  { x: +1, z: -1, reactionSign: +1 }, // M1 front-left
  { x: +1, z: +1, reactionSign: -1 }, // M2 front-right
  { x: -1, z: +1, reactionSign: +1 }, // M3 back-right
  { x: -1, z: -1, reactionSign: -1 }, // M4 back-left
] as const;

export const MOTOR_COUNT = MOTORS.length;

// A 5 inch racing quad, about 0.6 kg with battery.
export function createRacingQuad(): QuadParams {
  return {
    mass: 0.6,
    inertia: boxInertia(0.6, 0.25, 0.06, 0.25),
    armLength: 0.125,
    thrustCoeff: 1.5e-6,
    torqueCoeff: 2.4e-8,
  };
}

// The same quad with air drag. Without it, a quad that stops pushing keeps
// moving forever, which is correct in a vacuum but impossible to fly.
// Rotor drag is mostly linear in the speed; the body adds a quadratic part.
export function withAirDrag(
  params: QuadParams,
  linearDrag = 0.6,
  quadraticDrag = 0.02,
): QuadParams {
  return { ...params, linearDrag, quadraticDrag };
}

// Motor speed (rad/s) at which the total thrust equals the weight.
export function hoverSpeed(params: QuadParams): number {
  return Math.sqrt(
    (params.mass * GRAVITY) / (MOTOR_COUNT * params.thrustCoeff),
  );
}

export interface ThrustAndTorque {
  force: Vector3; // N, BODY frame (thrust always points along +y)
  torque: Vector3; // N·m, BODY frame
}

// motorSpeeds: angular speed of each motor in rad/s, in the order M1..M4.
// gains: the thrust of each motor is multiplied by this (the ground effect); default 1.
export function thrustAndTorque(
  params: QuadParams,
  motorSpeeds: readonly number[],
  gains?: readonly number[],
): ThrustAndTorque {
  const offset = params.armLength * Math.SQRT1_2; // motor position on x and z
  let totalThrust = 0;
  const torque = new Vector3();

  MOTORS.forEach((motor, i) => {
    const speed = motorSpeeds[i] ?? 0;
    const thrust = params.thrustCoeff * speed * speed * (gains?.[i] ?? 1);
    totalThrust += thrust;
    // Torque of the thrust: r x F, with r = (x, 0, z) and F = (0, thrust, 0)
    const position = params.motorPositions?.[i];
    const x = position ? position.x : motor.x * offset;
    const z = position ? position.z : motor.z * offset;
    torque.x += -z * thrust;
    torque.z += x * thrust;
    // Reaction torque of the propeller drag, around the vertical axis
    torque.y += motor.reactionSign * params.torqueCoeff * speed * speed;
  });

  return { force: new Vector3(0, totalThrust, 0), torque };
}

export interface QuadState {
  position: Vector3; // m, WORLD frame
  velocity: Vector3; // m/s, WORLD frame
  orientation: Quaternion; // body -> world
  omega: Vector3; // rad/s, BODY frame
}

export function createQuadState(): QuadState {
  return {
    position: new Vector3(),
    velocity: new Vector3(),
    orientation: new Quaternion(),
    omega: new Vector3(),
  };
}

// One physics step of the whole quadcopter (6DOF).
export function stepQuad(
  params: QuadParams,
  state: QuadState,
  motorSpeeds: readonly number[],
  dt: number,
  wind: Vector3 = NO_WIND, // m/s, the speed of the air (world frame)
): QuadState {
  const groundGains = rotorGroundGains(params, state.position, state.orientation, state.velocity, wind);
  let gains: readonly number[] = groundGains;
  if (params.propellerPitch) {
    // the air speed along the propellers' axis (the body +y): the thrust falls when the quad moves the way it pushes
    const up = bodyToWorld(state.orientation, new Vector3(0, 1, 0));
    const axial = state.velocity.clone().sub(wind).dot(up);
    gains = groundGains.map((gain, i) => gain * inflowGain(axial, motorSpeeds[i] ?? 0, params.propellerPitch ?? 0));
  }
  const { force, torque } = thrustAndTorque(params, motorSpeeds, gains);

  // Translation: thrust is converted from the body frame to the world frame
  const acceleration = bodyToWorld(state.orientation, force).divideScalar(
    params.mass,
  );
  acceleration.y -= GRAVITY;

  // Air drag always opposes the velocity relative to the AIR: F = -(c1 + c2·|v|)·v.
  // With wind, a quad that is standing still is pushed by the air.
  const relative = state.velocity.clone().sub(wind);
  const dragCoeff =
    (params.linearDrag ?? 0) +
    (params.quadraticDrag ?? 0) * relative.length();
  acceleration.addScaledVector(relative, -dragCoeff / params.mass);

  const velocity = state.velocity.clone().addScaledVector(acceleration, dt);
  const position = state.position.clone().addScaledVector(velocity, dt);

  // Rotation
  const rotation = stepRotation(
    params.inertia,
    { orientation: state.orientation, omega: state.omega },
    torque,
    dt,
  );

  return {
    position,
    velocity,
    orientation: rotation.orientation,
    omega: rotation.omega,
  };
}
