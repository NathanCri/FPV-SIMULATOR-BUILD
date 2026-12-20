import { Quaternion, Vector3 } from 'three';
import { AIR_DENSITY, GRAVITY } from './constants';
import {
  createTrainerAirfoil,
  dragCoefficient,
  dynamicPressure,
  liftCoefficient,
} from './aerodynamics';
import type { AirfoilParams } from './aerodynamics';
import { stepRotation } from './rigidBody';
import { bodyToWorld } from './rotation';
import type { QuadState } from './quadcopter';
import { NO_WIND } from './wind';

// A fixed-wing airplane is a rigid body with several aerodynamic PANELS
// (left wing, right wing, horizontal tail, vertical fin). Each panel feels the
// air that passes at ITS position, so the stability appears by itself:
//   - the tail gives pitch stability (and damping),
//   - the fin gives yaw stability (the weathervane effect),
//   - wings far from the center give roll damping,
//   - the dihedral (wings in a V shape) gives roll stability.
//
// Body frame (same as the quad): +x forward, +y up, +z right.
// Rotation around +x = roll (right side down), +y = yaw (turn left), +z = pitch (nose up).

const DEG = Math.PI / 180;

export interface Panel {
  name: string;
  position: Vector3; // m, BODY frame, where the force is applied
  chord: Vector3; // unit vector along the chord, pointing to the front edge
  normal: Vector3; // unit vector perpendicular to the panel: the "lift side"
  area: number; // m²
  airfoil: AirfoilParams;
  incidence: number; // rad, angle between the panel and the body (+ = front edge up)
  span?: number; // m, length of the panel along the wing (only used to DRAW it)
  // Control surface: with the input at +1 the angle of attack of the panel
  // changes by `maxDeflection` (it is the EFFECT of the surface, already
  // including that a real flap is less effective than a moving panel).
  control?: { channel: ControlChannel; maxDeflection: number };
}

// What the pilot (or the autopilot) commands.
//   throttle: 0..1
//   elevator: +1 = stick back = nose up
//   aileron:  +1 = stick right = roll right (right side down)
//   rudder:   +1 = pedal right = nose turns right
export type ControlChannel = 'elevator' | 'aileron' | 'rudder';
export interface FlightControls {
  throttle: number;
  elevator: number;
  aileron: number;
  rudder: number;
}
export const NO_CONTROLS: FlightControls = { throttle: 0, elevator: 0, aileron: 0, rudder: 0 };

const clamp = (value: number, min: number, max: number): number =>
  Math.min(max, Math.max(min, value));

// A propeller driven by an electric motor.
export interface Propulsion {
  position: Vector3; // m, BODY frame, where the thrust is applied
  direction: Vector3; // unit vector, BODY frame (+x = pushes the plane forward)
  staticThrust: number; // N, thrust at full throttle with the plane stopped
  zeroThrustSpeed: number; // m/s, airspeed where the thrust is 0 at full throttle
}

export interface AirplaneParams {
  mass: number; // kg
  inertia: Vector3; // kg·m², principal moments (x = roll, y = yaw, z = pitch)
  panels: Panel[];
  fuselageDragArea: number; // m², drag coefficient times frontal area of the body
  propulsion: Propulsion;
}

// The body's airplane state is the same as the quad's: position, velocity,
// orientation (body -> world) and angular velocity (BODY frame).
export type AirplaneState = QuadState;

export interface ForceAndTorque {
  force: Vector3; // N, BODY frame
  torque: Vector3; // N·m, BODY frame, around the center of mass
}

// Force of the air on one panel.
// velocityBody: velocity of the center of mass relative to the air (BODY frame).
// omega: angular velocity (BODY frame).
export function panelForce(
  panel: Panel,
  velocityBody: Vector3,
  omega: Vector3,
  deflection = 0, // rad, extra angle of attack from the control surface
): ForceAndTorque {
  // Velocity of the panel through the air: the body moves AND turns.
  const velocity = velocityBody.clone().add(new Vector3().crossVectors(omega, panel.position));

  const u = velocity.dot(panel.chord); // along the chord (forward = positive)
  const w = velocity.dot(panel.normal); // along the normal (up = positive)
  const speed = Math.hypot(u, w); // the speed along the span does not make lift
  if (speed < 1e-6) return { force: new Vector3(), torque: new Vector3() };

  // Angle of attack: the air comes from below when the panel moves up the chord and sinks
  const alpha = Math.atan2(-w, u) + panel.incidence + deflection;
  const qS = dynamicPressure(speed, AIR_DENSITY) * panel.area;
  const lift = qS * liftCoefficient(panel.airfoil, alpha);
  const drag = qS * dragCoefficient(panel.airfoil, alpha);

  // Drag points against the motion; lift is perpendicular to the motion, in the
  // chord-normal plane, on the normal side.
  const motionDirection = panel.chord.clone().multiplyScalar(u / speed).addScaledVector(panel.normal, w / speed);
  const liftDirection = panel.chord.clone().multiplyScalar(-w / speed).addScaledVector(panel.normal, u / speed);

  const force = liftDirection.multiplyScalar(lift).addScaledVector(motionDirection, -drag);
  const torque = new Vector3().crossVectors(panel.position, force);
  return { force, torque };
}

// Total force and torque of the air on the whole airplane (without gravity).
export function aerodynamics(
  plane: AirplaneParams,
  velocityBody: Vector3,
  omega: Vector3,
  controls: FlightControls = NO_CONTROLS,
): ForceAndTorque {
  const force = new Vector3();
  const torque = new Vector3();
  for (const panel of plane.panels) {
    const deflection = panel.control
      ? clamp(controls[panel.control.channel], -1, 1) * panel.control.maxDeflection
      : 0;
    const result = panelForce(panel, velocityBody, omega, deflection);
    force.add(result.force);
    torque.add(result.torque);
  }
  // Drag of the fuselage, applied at the center of mass (no torque)
  const speed = velocityBody.length();
  if (speed > 1e-6) {
    const drag = dynamicPressure(speed, AIR_DENSITY) * plane.fuselageDragArea;
    force.addScaledVector(velocityBody, -drag / speed);
  }
  return { force, torque };
}

// A model plane of 1 kg, with a 1.2 m wing.
export function createTrainerPlane(): AirplaneParams {
  const dihedral = 3 * DEG; // the wing tips are a little higher
  const wingAirfoil = createTrainerAirfoil(6);
  const tailAirfoil = createTrainerAirfoil(4);
  const finAirfoil = createTrainerAirfoil(2);
  const forward = new Vector3(1, 0, 0);
  const wingIncidence = 3 * DEG;
  return {
    mass: 1,
    inertia: new Vector3(0.03, 0.06, 0.05),
    fuselageDragArea: 0.003,
    panels: [
      {
        name: 'left wing',
        position: new Vector3(-0.02, 0, -0.3),
        chord: forward.clone(),
        normal: new Vector3(0, Math.cos(dihedral), Math.sin(dihedral)),
        area: 0.12,
        span: 0.6,
        airfoil: wingAirfoil,
        incidence: wingIncidence,
        // ailerons: the left wing goes up when the right one goes down
        control: { channel: 'aileron', maxDeflection: 4 * DEG },
      },
      {
        name: 'right wing',
        position: new Vector3(-0.02, 0, 0.3),
        chord: forward.clone(),
        normal: new Vector3(0, Math.cos(dihedral), -Math.sin(dihedral)),
        area: 0.12,
        span: 0.6,
        airfoil: wingAirfoil,
        incidence: wingIncidence,
        control: { channel: 'aileron', maxDeflection: -4 * DEG },
      },
      {
        name: 'horizontal tail',
        position: new Vector3(-0.6, 0, 0),
        chord: forward.clone(),
        normal: new Vector3(0, 1, 0),
        area: 0.04,
        span: 0.4,
        airfoil: tailAirfoil,
        incidence: -4 * DEG,
        // stick back = tail pushes DOWN = the angle of attack of the tail decreases
        control: { channel: 'elevator', maxDeflection: -6 * DEG },
      },
      {
        name: 'vertical fin',
        position: new Vector3(-0.6, 0.06, 0),
        chord: forward.clone(),
        normal: new Vector3(0, 0, 1),
        area: 0.02,
        span: 0.2,
        airfoil: finAirfoil,
        incidence: 0,
        // pedal right = the fin pushes the tail to the LEFT = the nose goes right
        control: { channel: 'rudder', maxDeflection: -15 * DEG },
      },
    ],
    propulsion: {
      position: new Vector3(0.4, 0, 0), // propeller on the nose
      direction: new Vector3(1, 0, 0),
      staticThrust: 10,
      zeroThrustSpeed: 25,
    },
  };
}

// Thrust of the propeller. A propeller pushes less when the air already moves
// fast through it: T = Tstatic * r * (r - Va / V0), where r is the throttle,
// Va the airspeed along the propeller axis and V0 the speed with no thrust at
// full throttle. It is never negative (a windmilling propeller is ignored).
export function propellerThrust(
  propulsion: Propulsion,
  velocityBody: Vector3,
  throttle: number,
): ForceAndTorque {
  const r = clamp(throttle, 0, 1);
  const axial = velocityBody.dot(propulsion.direction);
  const thrust = Math.max(
    0,
    propulsion.staticThrust * r * (r - axial / propulsion.zeroThrustSpeed),
  );
  const force = propulsion.direction.clone().multiplyScalar(thrust);
  return { force, torque: new Vector3().crossVectors(propulsion.position, force) };
}

export function airplaneWeight(plane: AirplaneParams): number {
  return plane.mass * GRAVITY;
}

export function createAirplaneState(): AirplaneState {
  return {
    position: new Vector3(),
    velocity: new Vector3(),
    orientation: new Quaternion(),
    omega: new Vector3(),
  };
}

// One physics step of the airplane (6DOF).
export function stepAirplane(
  plane: AirplaneParams,
  state: AirplaneState,
  dt: number,
  controls: FlightControls = NO_CONTROLS,
  wind: Vector3 = NO_WIND, // m/s, the speed of the air (world frame)
): AirplaneState {
  // What the wings feel is the velocity relative to the AIR (the airplane minus
  // the wind), written in the BODY frame.
  const velocityBody = bodyToWorld(state.orientation.clone().invert(), state.velocity.clone().sub(wind));
  const air = aerodynamics(plane, velocityBody, state.omega, controls);
  const thrust = propellerThrust(plane.propulsion, velocityBody, controls.throttle);
  const force = air.force.add(thrust.force);
  const torque = air.torque.add(thrust.torque);

  const acceleration = bodyToWorld(state.orientation, force).divideScalar(plane.mass);
  acceleration.y -= GRAVITY;

  const velocity = state.velocity.clone().addScaledVector(acceleration, dt);
  const position = state.position.clone().addScaledVector(velocity, dt);
  const rotation = stepRotation(
    plane.inertia,
    { orientation: state.orientation, omega: state.omega },
    torque,
    dt,
  );
  return { position, velocity, orientation: rotation.orientation, omega: rotation.omega };
}

export interface GlideTrim {
  alpha: number; // rad, angle of attack of the body
  pitch: number; // rad, nose up angle relative to the horizon
  flightPathAngle: number; // rad, negative = descending
  speed: number; // m/s
  state: AirplaneState; // the airplane in this steady glide, at the origin
}

// The steady glide of the airplane with no motor: the angle of attack where the
// pitching moment is zero (the tail balances the wing), and the speed where the
// total air force carries exactly the weight.
export function trimGlide(plane: AirplaneParams): GlideTrim {
  const still = new Vector3();
  const airAt = (alpha: number, speed: number): ForceAndTorque =>
    aerodynamics(plane, new Vector3(Math.cos(alpha), -Math.sin(alpha), 0).multiplyScalar(speed), still);

  // Bisection: the pitching moment goes from nose-up (+) to nose-down (-) as
  // alpha grows, because the airplane is stable. (The sign does not depend on
  // the speed, so a speed of 1 m/s is enough.)
  let low = (-5 * Math.PI) / 180;
  let high = (12 * Math.PI) / 180;
  for (let i = 0; i < 60; i++) {
    const middle = (low + high) / 2;
    if (airAt(middle, 1).torque.z > 0) low = middle;
    else high = middle;
  }
  const alpha = (low + high) / 2;

  // The air force grows with the speed squared: find the speed where it is the weight.
  const unit = airAt(alpha, 1).force;
  const speed = Math.sqrt(airplaneWeight(plane) / unit.length());

  // The nose angle that makes the air force point straight up
  const pitch = Math.PI / 2 - Math.atan2(unit.y, unit.x);
  const flightPathAngle = pitch - alpha;

  const state = createAirplaneState();
  state.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), pitch);
  state.velocity.set(Math.cos(flightPathAngle), Math.sin(flightPathAngle), 0).multiplyScalar(speed);
  return { alpha, pitch, flightPathAngle, speed, state };
}

export interface LevelTrim {
  alpha: number; // rad
  speed: number; // m/s
  throttle: number; // 0..1, the throttle that holds the speed
  state: AirplaneState; // flying level, at the origin
}

// Level flight with the controls centered: the angle of attack is the same as
// in the glide (the tail decides it), the speed is where the lift is the
// weight, and the motor only has to cancel the drag.
// Returns undefined if the motor is too weak to fly level at that speed.
export function trimLevelFlight(plane: AirplaneParams): LevelTrim | undefined {
  const glide = trimGlide(plane);
  const still = new Vector3();
  const flowAt = (angle: number, speed: number): Vector3 =>
    new Vector3(Math.cos(angle), -Math.sin(angle), 0).multiplyScalar(speed);

  let alpha = glide.alpha;
  let speed = glide.speed;
  let neededThrust = 0;

  // Three things depend on each other (a little), so we repeat until they settle:
  //  1. vertically, the air force plus the thrust carry the weight -> the speed
  //  2. horizontally, the thrust cancels the drag                    -> the thrust
  //  3. the pitching moments cancel, the one of the thrust included
  //     (a motor above or below the center of mass pushes the nose)    -> the angle
  for (let iteration = 0; iteration < 100; iteration++) {
    // In level flight the nose is at angle `alpha` above the horizon, so the
    // world vertical axis, in the body frame, is the y axis turned by `alpha`.
    const upInBody = new Vector3(Math.sin(alpha), Math.cos(alpha), 0);
    const flightDirection = flowAt(alpha, 1); // the airplane moves horizontally
    const unitAirUp = aerodynamics(plane, flowAt(alpha, 1), still).force.dot(upInBody);
    const thrustUp = plane.propulsion.direction.dot(upInBody);
    const thrustAlongFlight = plane.propulsion.direction.dot(flightDirection);

    const air = aerodynamics(plane, flowAt(alpha, speed), still).force;
    neededThrust = -air.dot(flightDirection) / thrustAlongFlight;
    speed = Math.sqrt((airplaneWeight(plane) - neededThrust * thrustUp) / unitAirUp);

    const thrustMoment =
      new Vector3().crossVectors(plane.propulsion.position, plane.propulsion.direction).z * neededThrust;
    let low = (-5 * Math.PI) / 180;
    let high = (12 * Math.PI) / 180;
    for (let i = 0; i < 50; i++) {
      const middle = (low + high) / 2;
      const moment = aerodynamics(plane, flowAt(middle, speed), still).torque.z + thrustMoment;
      if (moment > 0) low = middle;
      else high = middle;
    }
    alpha = (low + high) / 2;
  }

  // Solve r * (r - Va/V0) = T / Tstatic for the throttle r
  const axial = flowAt(alpha, speed).dot(plane.propulsion.direction) / plane.propulsion.zeroThrustSpeed;
  const throttle = (axial + Math.sqrt(axial * axial + (4 * neededThrust) / plane.propulsion.staticThrust)) / 2;
  if (!(throttle <= 1)) return undefined;

  const state = createAirplaneState();
  state.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), alpha);
  state.velocity.set(speed, 0, 0);
  return { alpha, speed, throttle, state };
}
