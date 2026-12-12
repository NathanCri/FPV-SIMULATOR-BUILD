import * as THREE from 'three';
import type { AirplaneParams, FlightControls, Panel } from '../physics/airplane';

// How much the control surfaces move on the screen compared to the real
// effect (a deflection of a few degrees would be hard to see).
const VISUAL_DEFLECTION_GAIN = 4;
// The propeller turns at thousands of rpm: shown much slower, like the quad.
const VISUAL_PROP_SPIN = 60; // rad/s at full throttle
const THICKNESS = 0.012; // m, thickness of wings and tail

export interface AirplaneModel {
  group: THREE.Group;
  propeller: THREE.Group;
  // Each control surface: the group that turns around the hinge, and what moves it
  flaps: { hinge: THREE.Group; panel: Panel }[];
}

// Builds a panel (wing, tail or fin) with the SAME size and position as in the
// physics. The panel is a thin box. If it has a control surface, the last 30%
// of the chord is a flap that moves around a hinge.
function buildPanel(panel: Panel, material: THREE.Material, flapMaterial: THREE.Material) {
  const span = panel.span ?? Math.sqrt(panel.area * 4);
  const chord = panel.area / span;

  const root = new THREE.Group();
  root.position.copy(panel.position);
  // The axes of the panel: x = chord (to the front), y = normal, z = span direction
  const spanAxis = new THREE.Vector3().crossVectors(panel.chord, panel.normal);
  root.quaternion.setFromRotationMatrix(
    new THREE.Matrix4().makeBasis(panel.chord, panel.normal, spanAxis),
  );

  const tilted = new THREE.Group(); // the incidence of the panel
  tilted.rotation.z = panel.incidence;
  root.add(tilted);

  let flapHinge: THREE.Group | undefined;
  if (panel.control) {
    const flapChord = chord * 0.3;
    const mainChord = chord - flapChord;
    const main = new THREE.Mesh(new THREE.BoxGeometry(mainChord, THICKNESS, span), material);
    main.position.x = flapChord / 2;
    tilted.add(main);

    // The hinge is at the front edge of the flap (where the main part ends);
    // the flap itself extends from there to the back.
    flapHinge = new THREE.Group();
    flapHinge.position.x = -chord / 2 + flapChord;
    const flap = new THREE.Mesh(new THREE.BoxGeometry(flapChord, THICKNESS * 0.8, span), flapMaterial);
    flap.position.x = -flapChord / 2;
    flapHinge.add(flap);
    tilted.add(flapHinge);
  } else {
    tilted.add(new THREE.Mesh(new THREE.BoxGeometry(chord, THICKNESS, span), material));
  }
  return { root, flapHinge };
}

export function createAirplaneModel(plane: AirplaneParams): AirplaneModel {
  const group = new THREE.Group();
  const white = new THREE.MeshLambertMaterial({ color: 0xe9edf5 });
  const red = new THREE.MeshLambertMaterial({ color: 0xd8372c });
  const dark = new THREE.MeshLambertMaterial({ color: 0x2b2f38 });
  const glass = new THREE.MeshLambertMaterial({ color: 0x6fa8dc, transparent: true, opacity: 0.8 });

  // Fuselage: a cylinder at the front and a cone to the tail (axes along x)
  const body = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.55, 20), white);
  body.rotation.z = Math.PI / 2;
  body.position.x = 0.125;
  group.add(body);
  const tailCone = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.045, 0.5, 20), white);
  tailCone.rotation.z = Math.PI / 2; // the small end goes to -x (the tail)
  tailCone.position.x = -0.4;
  group.add(tailCone);

  const canopy = new THREE.Mesh(new THREE.SphereGeometry(0.045, 16, 12), glass);
  canopy.scale.set(1.6, 0.8, 0.9);
  canopy.position.set(0.08, 0.035, 0);
  group.add(canopy);

  // Wheels, with the ground 0.1 m under the center of mass
  for (const z of [-0.12, 0.12]) {
    const strut = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.06, 0.012), dark);
    strut.position.set(0.08, -0.07, z * 0.7);
    group.add(strut);
    const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.016, 16), dark);
    wheel.rotation.x = Math.PI / 2;
    wheel.position.set(0.08, -0.065, z);
    group.add(wheel);
  }
  const tailWheel = new THREE.Mesh(new THREE.SphereGeometry(0.015, 8, 8), dark);
  tailWheel.position.set(-0.58, -0.05, 0);
  group.add(tailWheel);

  // Wings, tail and fin from the panels of the physics
  const flaps: AirplaneModel['flaps'] = [];
  for (const panel of plane.panels) {
    const isFin = Math.abs(panel.normal.z) > 0.9;
    const { root, flapHinge } = buildPanel(panel, isFin ? red : white, red);
    group.add(root);
    if (flapHinge) flaps.push({ hinge: flapHinge, panel });
  }

  // Propeller on the nose
  const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.02, 0.05, 16), red);
  spinner.rotation.z = -Math.PI / 2; // the tip goes to +x
  spinner.position.x = plane.propulsion.position.x + 0.025 - 0.02;
  group.add(spinner);
  const propeller = new THREE.Group();
  propeller.position.copy(plane.propulsion.position);
  const bladeMaterial = new THREE.MeshLambertMaterial({ color: 0x20242c, transparent: true, opacity: 0.8 });
  propeller.add(new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.24, 0.02), bladeMaterial));
  group.add(propeller);

  return { group, propeller, flaps };
}

// Moves the propeller and the control surfaces to show what the pilot is doing.
export function updateAirplaneModel(model: AirplaneModel, controls: FlightControls, dt: number) {
  model.propeller.rotation.x += controls.throttle * VISUAL_PROP_SPIN * dt;
  for (const { hinge, panel } of model.flaps) {
    if (!panel.control) continue;
    const input = controls[panel.control.channel];
    // A positive deflection (more angle of attack) puts the back edge DOWN
    hinge.rotation.z = input * panel.control.maxDeflection * VISUAL_DEFLECTION_GAIN;
  }
}
