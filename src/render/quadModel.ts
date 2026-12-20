import * as THREE from 'three';
import { MOTORS } from '../physics/quadcopter';
import type { QuadParams } from '../physics/quadcopter';

export interface QuadModel {
  group: THREE.Group;
  propellers: THREE.Group[]; // M1..M4
  fpvParts: ReadonlySet<THREE.Object3D>; // what the FPV camera sees of its own drone: the front arms, motors, propellers and LEDs
}

const PROP_RADIUS = 0.063; // m, a 5 inch propeller
// The propellers turn at about 1000 rad/s: on a 60 Hz screen that would look
// like a blur or turn backwards. We show them spinning much slower.
const VISUAL_SPIN = 0.04;

// Builds the 3D model with the real size of the quad. The model uses the same
// axes as the physics: +x forward, +y up, +z right.
export function createQuadModel(params: QuadParams): QuadModel {
  const group = new THREE.Group();
  const offset = params.armLength * Math.SQRT1_2;

  const dark = new THREE.MeshLambertMaterial({ color: 0x2b2f38 });
  const front = new THREE.MeshLambertMaterial({ color: 0xff7a1a });
  const metal = new THREE.MeshLambertMaterial({ color: 0x8a93a3 });
  const battery = new THREE.MeshLambertMaterial({ color: 0x3a6ea5 });
  const blade = new THREE.MeshLambertMaterial({
    color: 0xdfe6f3,
    transparent: true,
    opacity: 0.85,
  });

  // Central body and battery on top
  group.add(new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.035, 0.06), dark));
  const batteryMesh = new THREE.Mesh(new THREE.BoxGeometry(0.075, 0.025, 0.035), battery);
  batteryMesh.position.y = 0.03;
  group.add(batteryMesh);

  // Orange nose marker, pointing to +x (the front)
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.015, 0.04, 12), front);
  nose.rotation.z = -Math.PI / 2;
  nose.position.x = 0.07;
  group.add(nose);

  const led = new THREE.MeshBasicMaterial({ color: 0x39ff6a }); // the green LEDs on the front arms
  const fpvParts = new Set<THREE.Object3D>();
  const propellers: THREE.Group[] = [];
  MOTORS.forEach((motor) => {
    const mx = motor.x * offset;
    const mz = motor.z * offset;

    // Arm from the center to the motor (the front arms are orange)
    const arm = new THREE.Mesh(
      new THREE.BoxGeometry(params.armLength, 0.008, 0.014),
      motor.x > 0 ? front : dark,
    );
    arm.position.set(mx / 2, 0, mz / 2);
    arm.rotation.y = Math.atan2(-mz, mx);
    group.add(arm);
    if (motor.x > 0) fpvParts.add(arm);

    // Motor
    const can = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.022, 16), metal);
    can.position.set(mx, 0.012, mz);
    group.add(can);
    if (motor.x > 0) {
      fpvParts.add(can);
      // an LED strip on the arm, a bit before the motor
      const strip = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.004, 0.006), led);
      strip.position.set(mx * 0.62, 0.006, mz * 0.62);
      strip.rotation.y = Math.atan2(-mz, mx);
      group.add(strip);
      fpvParts.add(strip);
    }

    // Propeller with 3 blades
    const propeller = new THREE.Group();
    propeller.position.set(mx, 0.028, mz);
    for (let i = 0; i < 3; i++) {
      const bladeMesh = new THREE.Mesh(
        new THREE.BoxGeometry(2 * PROP_RADIUS, 0.002, 0.012),
        blade,
      );
      bladeMesh.rotation.y = (i * Math.PI) / 3;
      propeller.add(bladeMesh);
    }
    group.add(propeller);
    propellers.push(propeller);
    if (motor.x > 0) fpvParts.add(propeller);
  });

  return { group, propellers, fpvParts };
}

// In the FPV view only the parts that a camera on the frame would see are drawn (the front arms and
// propellers show at the edges of the picture, like on a real quad); in the other views, all of them.
export function showFpvParts(model: QuadModel, fpv: boolean) {
  for (const child of model.group.children) child.visible = !fpv || model.fpvParts.has(child);
}

// Spins the propellers according to the motor speeds. The reaction torque of
// the motor is the opposite of the propeller rotation, hence the minus sign.
export function spinPropellers(
  model: QuadModel,
  motorSpeeds: readonly number[],
  dt: number,
) {
  model.propellers.forEach((propeller, i) => {
    const motor = MOTORS[i];
    const speed = motorSpeeds[i] ?? 0;
    if (!motor) return;
    propeller.rotation.y += -motor.reactionSign * speed * VISUAL_SPIN * dt;
  });
}
