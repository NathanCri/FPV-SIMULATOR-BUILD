import { Vector3 } from 'three';
import { mix } from '../control/mixer';
import { mainChord, stabilityLabel } from '../drones/report';
import type { AirplaneDrone, Drone, QuadDrone } from '../drones/schema';
import { airplaneParamsFromDrone, quadParamsFromDrone } from '../parts/build';
import { massProperties } from '../parts/massProperties';
import { createTrainerAirfoil, liftCoefficient } from '../physics/aerodynamics';
import { aerodynamics, trimGlide, trimLevelFlight } from '../physics/airplane';
import type { AirplaneParams, ControlChannel } from '../physics/airplane';
import { staticMargin } from '../physics/airplaneStability';
import { AIR_DENSITY, GRAVITY } from '../physics/constants';
import { createRacingMotor } from '../physics/motors';
import { MOTOR_COUNT } from '../physics/quadcopter';
import { kgToLb, msToKmh, radToDeg } from '../units';

// The "live" numbers of the editor: what the design you are building will do,
// computed from the same functions the simulation uses. Nothing here is a rule
// of thumb: the static margin, the glide and the level flight come from the
// aerodynamics, and the hover from the mixer.

export interface Finding {
  severity: 'warning' | 'error'; // error = it will not fly
  code: string; // stable name, for tests and for the screen
  text: string;
}

export interface AirplaneNumbers {
  staticMargin: number; // fraction of the wing chord, negative = unstable
  glideSpeed?: number; // m/s
  glideAngleOfAttack?: number; // rad
  glideRatio?: number; // meters forward per meter down
  levelSpeed?: number; // m/s, steady level flight with the controls centered
  levelThrottle?: number; // 0..1
  stallSpeed: number; // m/s, estimated from the wing alone
  wingArea: number; // m²
  wingLoading: number; // kg/m²
  thrustToWeight: number;
}

export interface QuadNumbers {
  thrustToWeight: number; // all motors at full power / weight
  hoverMotorFractions: number[]; // speed of each motor in hover / maximum speed
  cgOffset: number; // m, horizontal distance from the CG to the middle of the motors
}

export interface DroneAnalysis {
  mass: number; // kg
  centerOfMass: Vector3; // m, design frame
  airplane?: AirplaneNumbers;
  quad?: QuadNumbers;
  findings: Finding[];
}

const DEG = Math.PI / 180;

// The highest lift coefficient of the wing airfoil before the stall.
function maxLiftCoefficient(aspectRatio: number): number {
  const airfoil = createTrainerAirfoil(aspectRatio);
  let best = 0;
  for (let degrees = 0; degrees <= 25; degrees += 0.25) {
    best = Math.max(best, liftCoefficient(airfoil, degrees * DEG));
  }
  return best;
}

// What each control must do. The torque is around the body axis (x = roll, y = yaw,
// z = pitch); `sign` is the direction a correct control turns the airplane.
const CONTROL_CHECKS: { channel: ControlChannel; axis: 'x' | 'y' | 'z'; sign: 1 | -1; code: string; text: string }[] = [
  { channel: 'elevator', axis: 'z', sign: 1, code: 'reversed-elevator', text: 'The elevator works backwards: pulling back pushes the nose DOWN. (A tail behind the wing must push down; a canard must push up.)' },
  { channel: 'aileron', axis: 'x', sign: 1, code: 'reversed-ailerons', text: 'The ailerons work backwards: stick right rolls the airplane to the left.' },
  { channel: 'rudder', axis: 'y', sign: -1, code: 'reversed-rudder', text: 'The rudder works backwards: the right pedal turns the nose to the left.' },
];

// Moves each control and checks that the airplane turns the right way.
function checkControls(plane: AirplaneParams, findings: Finding[]): void {
  const flow = new Vector3(12, 0, 0); // any normal flight speed works: only the sign matters
  const still = new Vector3();
  const rest = aerodynamics(plane, flow, still).torque;
  for (const check of CONTROL_CHECKS) {
    if (!plane.panels.some((panel) => panel.control?.channel === check.channel)) continue;
    const moved = aerodynamics(plane, flow, still, { throttle: 0, elevator: 0, aileron: 0, rudder: 0, [check.channel]: 1 }).torque;
    if ((moved[check.axis] - rest[check.axis]) * check.sign <= 0) {
      findings.push({ severity: 'error', code: check.code, text: check.text });
    }
  }
}

function analyzeAirplane(drone: AirplaneDrone, mass: number, findings: Finding[]): AirplaneNumbers {
  const plane = airplaneParamsFromDrone(drone);
  const horizontal = drone.surfaces.filter((surface) => surface.orientation === 'horizontal');
  const sided = horizontal.filter((surface) => surface.position.z !== 0);
  const wing = sided.length > 0 ? sided : horizontal;
  const wingArea = wing.reduce((sum, surface) => sum + surface.area, 0);
  const weight = mass * GRAVITY;
  const thrustToWeight = drone.propulsion.staticThrust / weight;

  const numbers: AirplaneNumbers = {
    staticMargin: Number.NaN,
    stallSpeed: Number.NaN,
    wingArea,
    wingLoading: wingArea > 0 ? mass / wingArea : Number.NaN,
    thrustToWeight,
  };

  if (wingArea === 0) {
    findings.push({ severity: 'error', code: 'no-wing', text: 'The airplane has no horizontal surface to make lift.' });
    return numbers;
  }
  const wingAspectRatio = (wing[0] as (typeof wing)[number]).aspectRatio;
  numbers.stallSpeed = Math.sqrt((2 * weight) / (AIR_DENSITY * wingArea * maxLiftCoefficient(wingAspectRatio)));

  checkControls(plane, findings);
  numbers.staticMargin = staticMargin(plane, mainChord(drone));
  const margin = numbers.staticMargin;
  if (!Number.isFinite(margin)) {
    findings.push({ severity: 'error', code: 'no-lift', text: 'The surfaces make no lift: the stability cannot be computed.' });
    return numbers;
  }
  if (margin < 0) {
    findings.push({
      severity: 'error',
      code: 'unstable',
      text: `Unstable (static margin ${(margin * 100).toFixed(0)}%): the center of mass is behind the neutral point and the airplane will flip. Move weight forward or the wing back.`,
    });
  } else if (margin < 0.05) {
    findings.push({
      severity: 'warning',
      code: 'barely-stable',
      text: `Barely stable (static margin ${(margin * 100).toFixed(0)}%): it will be very sensitive in pitch.`,
    });
  }
  // The glide and the level flight only make sense for a stable airplane
  if (margin > 0) {
    const glide = trimGlide(plane);
    numbers.glideSpeed = glide.speed;
    numbers.glideAngleOfAttack = glide.alpha;
    if (glide.flightPathAngle < 0) numbers.glideRatio = 1 / Math.tan(-glide.flightPathAngle);
    const level = trimLevelFlight(plane);
    if (level) {
      numbers.levelSpeed = level.speed;
      numbers.levelThrottle = level.throttle;
      if (level.throttle > 0.9) {
        findings.push({
          severity: 'warning',
          code: 'high-throttle',
          text: `It needs ${(level.throttle * 100).toFixed(0)}% throttle to fly level: no power left to climb.`,
        });
      }
    } else {
      findings.push({ severity: 'error', code: 'weak-motor', text: 'The motor is too weak to hold level flight.' });
    }
  }
  if (thrustToWeight < 0.5) {
    findings.push({
      severity: 'warning',
      code: 'low-thrust',
      text: `Thrust is only ${(thrustToWeight * 100).toFixed(0)}% of the weight: a very long runway is needed.`,
    });
  }
  return numbers;
}

function analyzeQuad(drone: QuadDrone, mass: number, findings: Finding[]): QuadNumbers {
  const params = quadParamsFromDrone(drone);
  const maxSpeed = createRacingMotor().maxSpeed;
  const weight = mass * GRAVITY;
  const thrustToWeight = (MOTOR_COUNT * params.thrustCoeff * maxSpeed ** 2) / weight;

  const positions = params.motorPositions ?? [];
  const hover = mix(params, { thrust: weight, torque: new Vector3() });
  const fractions = hover.map((speed) => speed / maxSpeed);

  // The middle of the motors, seen from the CG (motorPositions are measured from it)
  const middle = positions.reduce((sum, p) => sum.add(p), new Vector3()).divideScalar(MOTOR_COUNT || 1);
  const cgOffset = Math.hypot(middle.x, middle.z);

  if (thrustToWeight < 1) {
    findings.push({ severity: 'error', code: 'cannot-lift', text: `Thrust is ${thrustToWeight.toFixed(2)} times the weight: it can never take off.` });
  } else if (thrustToWeight < 2) {
    findings.push({ severity: 'warning', code: 'sluggish', text: `Thrust is only ${thrustToWeight.toFixed(1)} times the weight: it will feel sluggish (a racing quad has 4 or more).` });
  }
  const worst = Math.max(...fractions);
  if (thrustToWeight >= 1 && worst >= 1) {
    findings.push({ severity: 'error', code: 'motor-saturated', text: 'One motor is at full power just to hover: it has no way to control the quad.' });
  } else if (thrustToWeight >= 1 && worst > 0.9) {
    findings.push({ severity: 'warning', code: 'motor-limit', text: `One motor needs ${(worst * 100).toFixed(0)}% power in hover: almost no margin to control.` });
  }
  if (cgOffset > 0.02) {
    findings.push({
      severity: 'warning',
      code: 'cg-offset',
      text: `The center of mass is ${(cgOffset * 100).toFixed(1)} cm away from the middle of the motors: some motors work much harder than others.`,
    });
  }
  return { thrustToWeight, hoverMotorFractions: fractions, cgOffset };
}

export function analyzeDrone(drone: Drone): DroneAnalysis {
  const { mass, centerOfMass } = massProperties(drone.parts);
  const findings: Finding[] = [];
  const analysis: DroneAnalysis = { mass, centerOfMass, findings };
  if (drone.type === 'airplane') analysis.airplane = analyzeAirplane(drone, mass, findings);
  else analysis.quad = analyzeQuad(drone, mass, findings);
  return analysis;
}

// ---------------------------------------------------------------- the screen

const percent = (fraction: number): string => `${(fraction * 100).toFixed(0)}%`;

export function analysisLines(analysis: DroneAnalysis): string[] {
  const lines = [`Mass:          ${analysis.mass.toFixed(3)} kg (${kgToLb(analysis.mass).toFixed(3)} lb)`];
  const cg = analysis.centerOfMass;
  lines.push(`Center of mass: x ${cg.x.toFixed(3)}  y ${cg.y.toFixed(3)}  z ${cg.z.toFixed(3)} m`);

  const plane = analysis.airplane;
  if (plane) {
    if (Number.isFinite(plane.staticMargin)) {
      lines.push(`Static margin: ${percent(plane.staticMargin)} (${stabilityLabel(plane.staticMargin)})`);
    }
    if (plane.glideSpeed !== undefined) {
      const ratio = plane.glideRatio !== undefined ? `, glide ${plane.glideRatio.toFixed(1)}:1` : '';
      const alpha = plane.glideAngleOfAttack !== undefined ? `, angle ${radToDeg(plane.glideAngleOfAttack).toFixed(1)}°` : '';
      lines.push(`Glide:         ${plane.glideSpeed.toFixed(1)} m/s (${msToKmh(plane.glideSpeed).toFixed(0)} km/h)${alpha}${ratio}`);
    }
    if (plane.levelSpeed !== undefined && plane.levelThrottle !== undefined) {
      lines.push(`Level flight:  ${plane.levelSpeed.toFixed(1)} m/s (${msToKmh(plane.levelSpeed).toFixed(0)} km/h) at ${percent(plane.levelThrottle)} throttle`);
    }
    if (Number.isFinite(plane.stallSpeed)) {
      lines.push(`Stall speed:   ${plane.stallSpeed.toFixed(1)} m/s (${msToKmh(plane.stallSpeed).toFixed(0)} km/h), wing alone`);
      lines.push(`Wing loading:  ${plane.wingLoading.toFixed(1)} kg/m² (area ${plane.wingArea.toFixed(3)} m²)`);
    }
    lines.push(`Thrust/weight: ${plane.thrustToWeight.toFixed(2)}`);
  }

  const quad = analysis.quad;
  if (quad) {
    lines.push(`Thrust/weight: ${quad.thrustToWeight.toFixed(1)}`);
    lines.push(`Hover power:   ${quad.hoverMotorFractions.map((f, i) => `M${i + 1} ${percent(f)}`).join('  ')}`);
    lines.push(`CG off center: ${(quad.cgOffset * 100).toFixed(1)} cm`);
  }

  if (analysis.findings.length === 0) lines.push('No problems found.');
  for (const finding of analysis.findings) {
    lines.push(`${finding.severity === 'error' ? 'ERROR' : 'WARNING'}: ${finding.text}`);
  }
  return lines;
}
