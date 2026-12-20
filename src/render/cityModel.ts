import * as THREE from 'three';
import type { Blob, City, Piece } from '../world/city';

// The 3D model of the city. All the boxes go into ONE mesh (one draw call), each with its own
// color in the vertices; the round crowns of the trees and the bushes are two instanced meshes.

// 6 faces x 4 corners of a unit cube: position, normal
const FACES: readonly { normal: [number, number, number]; corners: [number, number, number][] }[] = [
  { normal: [1, 0, 0], corners: [[1, 0, 1], [1, 0, 0], [1, 1, 0], [1, 1, 1]] },
  { normal: [-1, 0, 0], corners: [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]] },
  { normal: [0, 1, 0], corners: [[0, 1, 1], [1, 1, 1], [1, 1, 0], [0, 1, 0]] },
  { normal: [0, -1, 0], corners: [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]] },
  { normal: [0, 0, 1], corners: [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]] },
  { normal: [0, 0, -1], corners: [[1, 0, 0], [0, 0, 0], [0, 1, 0], [1, 1, 0]] },
];

// The same piece always gets the same small change of brightness (no random numbers),
// so the walls are not all exactly the same color
function shade(piece: Piece): number {
  const b = piece.box;
  const h = Math.sin(b.minX * 12.9898 + b.minZ * 78.233 + b.minY * 37.719) * 43758.5453;
  return 0.94 + 0.12 * (h - Math.floor(h));
}

export interface BoxMeshData {
  positions: Float32Array;
  normals: Float32Array;
  colors: Float32Array;
  indices: Uint32Array;
}

export function boxMeshData(pieces: readonly Piece[]): BoxMeshData {
  const positions = new Float32Array(pieces.length * 24 * 3);
  const normals = new Float32Array(pieces.length * 24 * 3);
  const colors = new Float32Array(pieces.length * 24 * 3);
  const indices = new Uint32Array(pieces.length * 36);
  const color = new THREE.Color();
  pieces.forEach((piece, n) => {
    const b = piece.box;
    color.setHex(piece.color).multiplyScalar(piece.solid ? shade(piece) : 1);
    FACES.forEach((face, f) => {
      const vertex = n * 24 + f * 4;
      face.corners.forEach((corner, c) => {
        const at = (vertex + c) * 3;
        positions[at] = corner[0] ? b.maxX : b.minX;
        positions[at + 1] = corner[1] ? b.maxY : b.minY;
        positions[at + 2] = corner[2] ? b.maxZ : b.minZ;
        normals[at] = face.normal[0];
        normals[at + 1] = face.normal[1];
        normals[at + 2] = face.normal[2];
        colors[at] = color.r;
        colors[at + 1] = color.g;
        colors[at + 2] = color.b;
      });
      const i = n * 36 + f * 6;
      indices.set([vertex, vertex + 1, vertex + 2, vertex, vertex + 2, vertex + 3], i);
    });
  });
  return { positions, normals, colors, indices };
}

function blobMesh(blobs: readonly Blob[], cone: boolean): THREE.InstancedMesh | undefined {
  const list = blobs.filter((blob) => blob.cone === cone);
  if (list.length === 0) return undefined;
  const geometry = cone ? new THREE.ConeGeometry(1, 1, 7) : new THREE.IcosahedronGeometry(1, 1);
  const mesh = new THREE.InstancedMesh(geometry, new THREE.MeshLambertMaterial({ flatShading: true }), list.length);
  const matrix = new THREE.Matrix4();
  const color = new THREE.Color();
  list.forEach((blob, i) => {
    // a cone is 1 tall (radius 1), a ball is 2 tall (radius 1)
    const scaleY = cone ? blob.height : blob.height / 2;
    matrix.compose(
      new THREE.Vector3(blob.x, blob.y, blob.z),
      new THREE.Quaternion(),
      new THREE.Vector3(blob.radius, scaleY, blob.radius),
    );
    mesh.setMatrixAt(i, matrix);
    mesh.setColorAt(i, color.setHex(blob.color));
  });
  mesh.instanceMatrix.needsUpdate = true;
  if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
  return mesh;
}

export function createCityModel(city: City): THREE.Group {
  const group = new THREE.Group();
  const data = boxMeshData(city.pieces);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(data.positions, 3));
  geometry.setAttribute('normal', new THREE.BufferAttribute(data.normals, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(data.colors, 3));
  geometry.setIndex(new THREE.BufferAttribute(data.indices, 1));
  geometry.computeBoundingSphere();
  group.add(new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ vertexColors: true })));
  for (const cone of [false, true]) {
    const mesh = blobMesh(city.blobs, cone);
    if (mesh) group.add(mesh);
  }
  return group;
}
