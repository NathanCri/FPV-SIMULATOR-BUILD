// The world is made of BOXES that line up with the axes (position in meters).
// The same boxes are drawn and hit: what you see is what you crash into.
export interface Box {
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
}

export function box(minX: number, minY: number, minZ: number, maxX: number, maxY: number, maxZ: number): Box {
  return { minX, minY, minZ, maxX, maxY, maxZ };
}

// A box from its center and its full size
export function boxAt(cx: number, cy: number, cz: number, sx: number, sy: number, sz: number): Box {
  return box(cx - sx / 2, cy - sy / 2, cz - sz / 2, cx + sx / 2, cy + sy / 2, cz + sz / 2);
}

export function boxesOverlap(a: Box, b: Box): boolean {
  return a.minX < b.maxX && a.maxX > b.minX && a.minY < b.maxY && a.maxY > b.minY && a.minZ < b.maxZ && a.maxZ > b.minZ;
}

export function unionOf(boxes: readonly Box[]): Box {
  const result = box(Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity);
  for (const b of boxes) {
    result.minX = Math.min(result.minX, b.minX);
    result.minY = Math.min(result.minY, b.minY);
    result.minZ = Math.min(result.minZ, b.minZ);
    result.maxX = Math.max(result.maxX, b.maxX);
    result.maxY = Math.max(result.maxY, b.maxY);
    result.maxZ = Math.max(result.maxZ, b.maxZ);
  }
  return result;
}

export function growBox(b: Box, x: number, y: number, z: number): Box {
  return box(b.minX - x, b.minY - y, b.minZ - z, b.maxX + x, b.maxY + y, b.maxZ + z);
}

// A group of boxes that belong together (one building, one tree) and a box around all of them.
// The collision looks at the box around first, so a building that is far away costs one check.
export interface Collider {
  name: string;
  bounds: Box;
  boxes: Box[];
}

export function collider(name: string, boxes: Box[]): Collider {
  return { name, bounds: unionOf(boxes), boxes };
}
