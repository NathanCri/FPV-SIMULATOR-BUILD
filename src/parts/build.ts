import { Vector3 } from 'three';
import { massProperties, principalMoments } from './massProperties';
import type { Part } from './massProperties';
import { loadRacingQuad, loadTrainerPlane } from '../drones/library';
import type { AirplaneDrone, QuadDrone, SurfaceSpec } from '../drones/schema';
import { createTrainerAirfoil } from '../physics/aerodynamics';
import type { AirplaneParams, Panel, Propulsion } from '../physics/airplane';
import { MOTOR_COUNT } from '../physics/quadcopter';
import { DEFAULT_PROPELLER_PITCH } from '../physics/propellerInflow';
import type { QuadParams } from '../physics/quadcopter';

// From a list of PARTS to the numbers the physics uses.
// Everything the physics needs is measured from the CENTER OF MASS, so when a
// part moves, the center of mass moves, and the wings, tail and motors are
// suddenly in other places relative to it. That is what changes how it flies.

// ---------------------------------------------------------------- quadcopter

// What does not come from the parts: the thrust and torque coefficients of the
// motors and propellers, and the air drag. (A full QuadParams also works: its
// mass, inertia and positions are ignored and replaced by the ones of the parts.)
export type QuadBase = Omit<QuadParams, 'mass' | 'inertia' | 'armLength' | 'motorPositions'>;

export function buildQuad(parts: readonly Part[], base: QuadBase): QuadParams {
  const properties = massProperties(parts);

  const motorPositions: Vector3[] = [];
  for (let i = 1; i <= MOTOR_COUNT; i++) {
    const motor = parts.find((part) => part.tag === `motor${i}`);
    if (!motor) throw new Error(`The quad needs a part with the tag "motor${i}"`);
    motorPositions.push(motor.position.clone().sub(properties.centerOfMass));
  }
  const armLength =
    motorPositions.reduce((sum, position) => sum + Math.hypot(position.x, position.z), 0) /
    MOTOR_COUNT;

  return {
    ...base,
    mass: properties.mass,
    inertia: principalMoments(properties),
    armLength,
    motorPositions,
  };
}

export function createRacingQuadFromParts(base: QuadBase): QuadParams {
  return buildQuad(loadRacingQuad().parts, base);
}

// The area (m²) that the parts show to the air, the average of the front and the side views.
// (The parts are boxes, and one that hides behind another still counts.)
export function frontArea(parts: readonly Part[]): number {
  return parts.reduce((sum, { size }) => sum + (size.y * (size.x + size.z)) / 2, 0);
}

// A quad drone (the content of a JSON file) as the numbers the physics uses.
export function quadParamsFromDrone(drone: QuadDrone): QuadParams {
  return buildQuad(drone.parts, {
    thrustCoeff: drone.thrustCoeff,
    torqueCoeff: drone.torqueCoeff,
    linearDrag: drone.linearDrag,
    quadraticDrag: drone.quadraticDrag * (frontArea(drone.parts) / frontArea(loadRacingQuad().parts)),
    propellerPitch: DEFAULT_PROPELLER_PITCH,
  });
}

// ------------------------------------------------------------------ airplane

// An airplane design: the parts (for mass, center of mass and inertia) and the
// aerodynamic surfaces, motor and body, all in the SAME design frame.
export interface AirplaneDesign {
  parts: Part[];
  surfaces: Panel[]; // positions in the design frame
  fuselageDragArea: number; // m²
  propulsion: Propulsion; // position in the design frame
}

export function buildAirplane(design: AirplaneDesign): AirplaneParams {
  const properties = massProperties(design.parts);
  const cg = properties.centerOfMass;
  return {
    mass: properties.mass,
    inertia: principalMoments(properties),
    fuselageDragArea: design.fuselageDragArea,
    panels: design.surfaces.map((panel) => ({
      ...panel,
      position: panel.position.clone().sub(cg),
    })),
    propulsion: {
      ...design.propulsion,
      position: design.propulsion.position.clone().sub(cg),
    },
  };
}

// A surface of the file (angles in degrees, dihedral and orientation) as the
// panel the aerodynamics uses (unit vectors, radians).
export function surfaceToPanel(spec: SurfaceSpec): Panel {
  const dihedral = (spec.dihedralDeg * Math.PI) / 180;
  // The tip is higher than the root: the lift leans toward the middle of the plane
  const side = Math.sign(spec.position.z);
  const normal =
    spec.orientation === 'vertical'
      ? new Vector3(0, 0, 1)
      : new Vector3(0, Math.cos(dihedral), -side * Math.sin(dihedral));
  const panel: Panel = {
    name: spec.name,
    position: spec.position.clone(),
    chord: new Vector3(1, 0, 0),
    normal,
    area: spec.area,
    span: spec.span,
    airfoil: createTrainerAirfoil(spec.aspectRatio),
    incidence: (spec.incidenceDeg * Math.PI) / 180,
  };
  if (spec.control) {
    panel.control = {
      channel: spec.control.channel,
      maxDeflection: (spec.control.effectDeg * Math.PI) / 180,
    };
  }
  return panel;
}

export function airplaneDesignFromDrone(drone: AirplaneDrone): AirplaneDesign {
  return {
    parts: drone.parts,
    surfaces: drone.surfaces.map(surfaceToPanel),
    fuselageDragArea: drone.fuselageDragArea,
    propulsion: {
      position: drone.propulsion.position.clone(),
      direction: new Vector3(1, 0, 0), // the propeller pushes straight forward
      staticThrust: drone.propulsion.staticThrust,
      zeroThrustSpeed: drone.propulsion.zeroThrustSpeed,
    },
  };
}

// An airplane drone (the content of a JSON file) as the numbers the physics uses.
export function airplaneParamsFromDrone(drone: AirplaneDrone): AirplaneParams {
  return buildAirplane(airplaneDesignFromDrone(drone));
}

// The standard trainer. With `parts` you can try other parts on the same wings.
export function createTrainerDesign(parts?: Part[]): AirplaneDesign {
  const drone = loadTrainerPlane();
  return airplaneDesignFromDrone(parts ? { ...drone, parts } : drone);
}
