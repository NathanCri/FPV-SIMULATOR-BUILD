import { Vector3 } from 'three';

// A drone is built from PARTS (frame, battery, motors, wing...). Each part has
// a mass and a place. From them we compute what the physics needs: the total
// mass, the CENTER OF MASS (where the drone balances) and the INERTIA (how hard
// it is to make the drone turn).
//
// Design frame (the place where the parts are put): +x forward, +y up, +z right,
// the origin is anywhere you like (for example the nose, or the wing).
// All values in SI units (kg, m).

export interface Part {
  name: string;
  mass: number; // kg
  position: Vector3; // m, center of the part in the design frame
  size: Vector3; // m, a box around the part (x = length, y = height, z = width), to compute its inertia
  // A label that tells the physics what this part IS, when it matters:
  // 'motor1'..'motor4' for the quad (M1 front left, M2 front right, M3 back right, M4 back left).
  tag?: string;
}

// The inertia tensor of a body, around a point, in the axes of the design frame:
//   | xx xy xz |
//   | xy yy yz |
//   | xz yz zz |   (kg·m²)
// xx is the resistance to roll (turn around the nose axis x), yy to yaw
// (around y) and zz to pitch (around z). The off-diagonal terms are zero when
// the drone is symmetric.
export interface InertiaTensor {
  xx: number;
  yy: number;
  zz: number;
  xy: number;
  xz: number;
  yz: number;
}

export interface MassProperties {
  mass: number; // kg
  centerOfMass: Vector3; // m, in the design frame
  inertia: InertiaTensor; // kg·m², around the center of mass
}

// Inertia of a solid box with uniform density, around its own center.
export function boxInertiaTensor(mass: number, size: Vector3): InertiaTensor {
  return {
    xx: (mass * (size.y * size.y + size.z * size.z)) / 12,
    yy: (mass * (size.x * size.x + size.z * size.z)) / 12,
    zz: (mass * (size.x * size.x + size.y * size.y)) / 12,
    xy: 0,
    xz: 0,
    yz: 0,
  };
}

// Mass, center of mass and inertia around the center of mass of a group of parts.
// Each part is a box; the parallel axis theorem moves its inertia from its own
// center to the center of mass of the whole drone:
//   I = I_own + m * (|d|² · identity - d·dᵀ),  with d = part center - center of mass
export function massProperties(parts: readonly Part[]): MassProperties {
  const mass = parts.reduce((sum, part) => sum + part.mass, 0);
  if (!(mass > 0)) throw new Error('A drone needs parts with mass');

  const centerOfMass = new Vector3();
  for (const part of parts) centerOfMass.addScaledVector(part.position, part.mass / mass);

  const inertia: InertiaTensor = { xx: 0, yy: 0, zz: 0, xy: 0, xz: 0, yz: 0 };
  for (const part of parts) {
    const own = boxInertiaTensor(part.mass, part.size);
    const d = part.position.clone().sub(centerOfMass);
    inertia.xx += own.xx + part.mass * (d.y * d.y + d.z * d.z);
    inertia.yy += own.yy + part.mass * (d.x * d.x + d.z * d.z);
    inertia.zz += own.zz + part.mass * (d.x * d.x + d.y * d.y);
    inertia.xy -= part.mass * d.x * d.y;
    inertia.xz -= part.mass * d.x * d.z;
    inertia.yz -= part.mass * d.y * d.z;
  }
  return { mass, centerOfMass, inertia };
}

// The three principal moments (x = roll, y = yaw, z = pitch) that the physics uses.
// They are exact only if the off-diagonal terms are zero: that is, when the
// drone is symmetric (left/right, and the same for the other planes that matter).
export function principalMoments(properties: MassProperties): Vector3 {
  const { xx, yy, zz } = properties.inertia;
  return new Vector3(xx, yy, zz);
}

// How far the drone is from having its axes as principal axes: the biggest
// off-diagonal term compared to the smallest diagonal term. 0 = perfect.
// (A normal airplane has a little in xy: the engine is in front and the
// battery is low, but it is small and the simplification is fine.)
export function inertiaAsymmetry(properties: MassProperties): number {
  const { xx, yy, zz, xy, xz, yz } = properties.inertia;
  const biggest = Math.max(Math.abs(xy), Math.abs(xz), Math.abs(yz));
  return biggest / Math.min(xx, yy, zz);
}

// Moves the origin of the design frame: all the parts move by the same amount.
// The mass properties do not change, except that the center of mass moves with them.
export function translateParts(parts: readonly Part[], offset: Vector3): Part[] {
  return parts.map((part) => ({ ...part, position: part.position.clone().add(offset) }));
}
