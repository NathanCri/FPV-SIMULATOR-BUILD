import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { FlightController } from '../src/control/flightController';
import { mix, solveLinearSystem } from '../src/control/mixer';
import { buildAirplane, buildQuad, createRacingQuadFromParts, createTrainerDesign } from '../src/parts/build';
import { createRacingQuadParts, createTrainerPlaneParts } from '../src/parts/examples';
import { massProperties, principalMoments } from '../src/parts/massProperties';
import type { Part } from '../src/parts/massProperties';
import { stepAirplane, trimGlide, trimLevelFlight } from '../src/physics/airplane';
import { staticMargin } from '../src/physics/airplaneStability';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';
import { GROUND_CLEARANCE, applyGround } from '../src/physics/ground';
import { createRacingMotor } from '../src/physics/motors';
import { MOTORS, createRacingQuad, hoverSpeed, thrustAndTorque, withAirDrag } from '../src/physics/quadcopter';
import type { QuadParams } from '../src/physics/quadcopter';
import { bodyToWorld } from '../src/physics/rotation';
import { createVehicle, stepVehicle } from '../src/physics/vehicle';

const DEG = Math.PI / 180;
const CHORD = 0.2; // m, the wing chord of the trainer

function movePart(parts: Part[], namePrefix: string, dx: number, dy = 0): Part[] {
  return parts.map((p) =>
    p.name.startsWith(namePrefix) ? { ...p, position: p.position.clone().add(new Vector3(dx, dy, 0)) } : p,
  );
}

describe('quad built from parts', () => {
  const base = createRacingQuad();
  const quad = createRacingQuadFromParts(base);

  it('takes the mass and the inertia from the parts and keeps the motor coefficients', () => {
    const properties = massProperties(createRacingQuadParts());
    expect(quad.mass).toBeCloseTo(0.6, 9);
    expect(quad.inertia.distanceTo(principalMoments(properties))).toBeCloseTo(0, 12);
    expect(quad.thrustCoeff).toBe(base.thrustCoeff);
    expect(quad.torqueCoeff).toBe(base.torqueCoeff);
  });

  it('the arm length is the distance from the motors to the center of mass (5 inch: 125 mm)', () => {
    expect(quad.armLength).toBeCloseTo(0.125, 3);
    expect(quad.motorPositions?.length).toBe(4);
  });

  it('the motors are measured from the center of mass: front ones are closer if the CG is forward', () => {
    const [m1, , m3] = quad.motorPositions ?? [];
    // the center of mass is a little in front of the middle of the motors
    expect(m1?.x).toBeLessThan(0.125 * Math.SQRT1_2);
    expect(Math.abs(m3?.x ?? 0)).toBeGreaterThan(0.125 * Math.SQRT1_2);
  });

  it('fails if a motor is missing', () => {
    const noMotor = createRacingQuadParts().filter((p) => p.tag !== 'motor3');
    expect(() => buildQuad(noMotor, base)).toThrow(/motor3/);
  });

  it('with the same speed on the four motors, a center of mass out of the middle makes a pitching torque', () => {
    const speeds = new Array<number>(4).fill(hoverSpeed(quad));
    const { torque, force } = thrustAndTorque(quad, speeds);
    // the center of mass is in front of the middle of the motors: more weight on the nose
    expect(torque.z).toBeLessThan(0);
    // torque = (sum of x of the motors) * thrust of each motor
    const eachThrust = force.y / 4;
    const sumX = (quad.motorPositions ?? []).reduce((s, p) => s + p.x, 0);
    expect(torque.z).toBeCloseTo(sumX * eachThrust, 9);
    expect(torque.x).toBeCloseTo(0, 12);
  });

  it('a symmetric quad (perfect X) has no torque with equal speeds, like before', () => {
    const plain = createRacingQuad();
    const speeds = new Array<number>(4).fill(hoverSpeed(plain));
    expect(thrustAndTorque(plain, speeds).torque.length()).toBeCloseTo(0, 12);
  });
});

describe('mixer for motors in any position', () => {
  const quad = createRacingQuadFromParts(createRacingQuad());
  const weight = quad.mass * GRAVITY;

  it('is the inverse of the physics: the motors give exactly the command', () => {
    const commands = [
      { thrust: weight, torque: new Vector3(0, 0, 0) },
      { thrust: 1.3 * weight, torque: new Vector3(0.02, 0.003, -0.015) },
      { thrust: weight, torque: new Vector3(-0.01, -0.004, 0.02) },
    ];
    for (const command of commands) {
      const result = thrustAndTorque(quad, mix(quad, command));
      expect(result.force.y).toBeCloseTo(command.thrust, 7);
      expect(result.torque.x).toBeCloseTo(command.torque.x, 7);
      expect(result.torque.y).toBeCloseTo(command.torque.y, 7);
      expect(result.torque.z).toBeCloseTo(command.torque.z, 7);
    }
  });

  it('to hover without turning, the motors must NOT run at the same speed (the CG is not centered)', () => {
    const speeds = mix(quad, { thrust: weight, torque: new Vector3() });
    const front = speeds[0] ?? 0;
    const back = speeds[2] ?? 0;
    expect(Math.abs(front - back)).toBeGreaterThan(1);
    // the center of mass is closer to the front motors, so they need to push harder
    expect(front).toBeGreaterThan(back);
  });

  it('gives the same answer as the simple formula when the motors are in a perfect X', () => {
    const plain = createRacingQuad();
    const offset = plain.armLength * Math.SQRT1_2;
    const withPositions: QuadParams = {
      ...plain,
      motorPositions: MOTORS.map((m) => new Vector3(m.x * offset, 0, m.z * offset)),
    };
    const command = { thrust: 7, torque: new Vector3(0.01, 0.002, -0.02) };
    const simple = mix(plain, command);
    const general = mix(withPositions, command);
    simple.forEach((speed, i) => expect(general[i]).toBeCloseTo(speed, 6));
  });
});

describe('linear system solver', () => {
  it('solves a small system', () => {
    // 2x + y = 5 ; x - y = 1  ->  x = 2, y = 1
    const [x, y] = solveLinearSystem([[2, 1], [1, -1]], [5, 1]);
    expect(x).toBeCloseTo(2, 12);
    expect(y).toBeCloseTo(1, 12);
  });

  it('needs row swaps when the first number is zero', () => {
    const [x, y] = solveLinearSystem([[0, 2], [3, 1]], [4, 5]);
    expect(x).toBeCloseTo(1, 12);
    expect(y).toBeCloseTo(2, 12);
  });

  it('refuses a system without solution (two equal rows)', () => {
    expect(() => solveLinearSystem([[1, 1], [2, 2]], [1, 2])).toThrow();
  });
});

// Flies a quad with the real flight controller: takes off with [W], then hovers.
function hover(params: QuadParams, seconds: number) {
  const motor = createRacingMotor();
  const flight = new FlightController(params);
  let vehicle = createVehicle(0);
  vehicle.state.position.y = GROUND_CLEARANCE;
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) {
    const keys = new Set<string>(i * PHYSICS_DT < 1 ? ['KeyW'] : []);
    const targets = flight.update(vehicle, keys, PHYSICS_DT);
    const next = stepVehicle(params, motor, vehicle, targets, PHYSICS_DT);
    vehicle = { ...next, state: applyGround(next.state, PHYSICS_DT) };
  }
  return vehicle.state;
}

describe('flying the quad built from parts', () => {
  const base = createRacingQuad();

  it('takes off and hovers: wings level, not drifting', () => {
    const state = hover(withAirDrag(createRacingQuadFromParts(base)), 8);
    expect(state.position.y).toBeGreaterThan(1);
    const up = bodyToWorld(state.orientation, new Vector3(0, 1, 0));
    expect(Math.acos(up.y) / DEG).toBeLessThan(1.5);
    expect(state.velocity.length()).toBeLessThan(0.3);
  });

  it('still hovers with the battery 3 cm forward (the controller compensates the balance)', () => {
    const parts = movePart(createRacingQuadParts(), 'battery', 0.03);
    const state = hover(withAirDrag(buildQuad(parts, base)), 8);
    expect(state.position.y).toBeGreaterThan(1);
    const up = bodyToWorld(state.orientation, new Vector3(0, 1, 0));
    expect(Math.acos(up.y) / DEG).toBeLessThan(2);
    expect(state.velocity.length()).toBeLessThan(0.4);
  });

  it('a heavier battery needs more thrust: the hover speed of the motors goes up', () => {
    const heavy = createRacingQuadParts().map((p) => (p.name.startsWith('battery') ? { ...p, mass: 0.3 } : p));
    const light = createRacingQuadFromParts(base);
    expect(hoverSpeed(buildQuad(heavy, base))).toBeGreaterThan(hoverSpeed(light));
  });
});

describe('airplane built from parts', () => {
  const design = createTrainerDesign();
  const plane = buildAirplane(design);

  it('takes mass and inertia from the parts', () => {
    const properties = massProperties(design.parts);
    expect(plane.mass).toBeCloseTo(1, 9);
    expect(plane.inertia.distanceTo(principalMoments(properties))).toBeCloseTo(0, 12);
  });

  it('measures the wings, tail and motor from the center of mass', () => {
    const cg = massProperties(design.parts).centerOfMass;
    plane.panels.forEach((panel, i) => {
      const original = design.surfaces[i];
      expect(original).toBeDefined();
      expect(panel.position.distanceTo(original?.position.clone().sub(cg) ?? new Vector3())).toBeCloseTo(0, 12);
    });
    expect(plane.propulsion.position.distanceTo(design.propulsion.position.clone().sub(cg))).toBeCloseTo(0, 12);
  });

  it('flies like the airplane we had: the glide speed is the same within 3%', () => {
    const before = trimGlide(buildAirplane({ ...design, parts: createTrainerPlaneParts() }));
    expect(before.speed).toBeGreaterThan(11.5);
    expect(before.speed).toBeLessThan(13.1);
  });

  it('is stable in pitch: the neutral point is behind the center of mass', () => {
    const margin = staticMargin(plane, CHORD);
    expect(margin).toBeGreaterThan(0.05);
    expect(margin).toBeLessThan(1);
  });

  it('battery forward = center of mass forward = more stable, and the airplane flies faster', () => {
    const baseline = trimGlide(plane);
    const forwardPlane = buildAirplane(createTrainerDesign(movePart(createTrainerPlaneParts(), 'battery', 0.05)));
    const backPlane = buildAirplane(createTrainerDesign(movePart(createTrainerPlaneParts(), 'battery', -0.05)));
    expect(staticMargin(forwardPlane, CHORD)).toBeGreaterThan(staticMargin(plane, CHORD));
    expect(staticMargin(backPlane, CHORD)).toBeLessThan(staticMargin(plane, CHORD));
    // the heavy nose points the airplane down: lower angle of attack, more speed
    expect(trimGlide(forwardPlane).speed).toBeGreaterThan(baseline.speed);
    expect(trimGlide(forwardPlane).alpha).toBeLessThan(baseline.alpha);
    expect(trimGlide(backPlane).speed).toBeLessThan(baseline.speed);
  });

  it('a heavier airplane flies faster to carry the weight (speed ~ square root of the weight)', () => {
    const cg = massProperties(design.parts).centerOfMass;
    const ballast: Part = { name: 'ballast', mass: 0.5, position: cg.clone(), size: new Vector3(0.05, 0.05, 0.05) };
    const heavy = buildAirplane(createTrainerDesign([...createTrainerPlaneParts(), ballast]));
    const light = trimGlide(plane);
    const heavier = trimGlide(heavy);
    expect(heavier.speed / light.speed).toBeCloseTo(Math.sqrt(1.5), 1);
  });

  it('flies level for 10 s with the battery moved 5 cm to either side', () => {
    for (const dx of [-0.05, 0.05]) {
      const variant = buildAirplane(createTrainerDesign(movePart(createTrainerPlaneParts(), 'battery', dx)));
      const trim = trimLevelFlight(variant);
      expect(trim).toBeDefined();
      if (!trim) return;
      let state = trim.state;
      for (let i = 0; i < 10 * 500; i++) {
        state = stepAirplane(variant, state, PHYSICS_DT, {
          throttle: trim.throttle,
          elevator: 0,
          aileron: 0,
          rudder: 0,
        });
      }
      expect(Math.abs(state.position.y)).toBeLessThan(0.3);
      expect(state.velocity.length()).toBeCloseTo(trim.speed, 0);
    }
  });

  it('with a heavy weight at the tail the center of mass goes behind the neutral point: UNSTABLE, it flips', () => {
    const ballast: Part = { name: 'ballast', mass: 0.5, position: new Vector3(-0.6, 0, 0), size: new Vector3(0.05, 0.05, 0.05) };
    const tailHeavy = buildAirplane(createTrainerDesign([...createTrainerPlaneParts(), ballast]));
    expect(staticMargin(tailHeavy, CHORD)).toBeLessThan(0);

    // a tiny 2 degree disturbance from the (approximate) glide...
    const start = trimGlide(tailHeavy).state;
    let state = {
      ...start,
      orientation: start.orientation.clone().multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), 2 * DEG)),
    };
    let maxAlpha = 0;
    for (let i = 0; i < 2 * 500; i++) {
      state = stepAirplane(tailHeavy, state, PHYSICS_DT);
      const v = bodyToWorld(state.orientation.clone().invert(), state.velocity);
      maxAlpha = Math.max(maxAlpha, Math.abs(Math.atan2(-v.y, v.x)));
    }
    // ...grows into a tumble (a stable airplane would stay below 6 degrees)
    expect(maxAlpha / DEG).toBeGreaterThan(30);
  });
});
