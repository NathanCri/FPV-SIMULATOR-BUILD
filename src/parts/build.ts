import { Vector3 } from 'three';
import { createRacingQuadParts, createTrainerPlaneParts } from './examples';
import { massProperties, principalMoments } from './massProperties';
import type { Part } from './massProperties';
import { createTrainerPlane } from '../physics/airplane';
import type { AirplaneParams, Panel, Propulsion } from '../physics/airplane';
import { MOTOR_COUNT } from '../physics/quadcopter';
import type { QuadParams } from '../physics/quadcopter';

// From a list of PARTS to the numbers the physics uses.
// Everything the physics needs is measured from the CENTER OF MASS, so when a
// part moves, the center of mass moves, and the wings, tail and motors are
// suddenly in other places relative to it. That is what changes how it flies.

// ---------------------------------------------------------------- quadcopter

// `base` has what does not come from the parts: the thrust and torque
// coefficients of the motors and propellers, and the air drag.
export function buildQuad(parts: readonly Part[], base: QuadParams): QuadParams {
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

export function createRacingQuadFromParts(base: QuadParams): QuadParams {
  return buildQuad(createRacingQuadParts(), base);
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

// The trainer: the surfaces are the ones we already had, the parts are the list
// of real components.
export function createTrainerDesign(parts: Part[] = createTrainerPlaneParts()): AirplaneDesign {
  const base = createTrainerPlane();
  return {
    parts,
    surfaces: base.panels,
    fuselageDragArea: base.fuselageDragArea,
    propulsion: base.propulsion,
  };
}
