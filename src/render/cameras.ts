import { Matrix4, Quaternion, Vector3 } from 'three';
import { bodyToWorld, quatFromAxisAngle } from '../physics/rotation';
import type { QuadState } from '../physics/quadcopter';

export type CameraMode = 'chase' | 'fpv' | 'fixed';
export const CAMERA_MODES: readonly CameraMode[] = ['chase', 'fpv', 'fixed'];

// Where the camera is and where it looks. A Three.js camera looks along its
// own -z axis, with +y as "up".
export interface CameraPose {
  position: Vector3; // m, world frame
  orientation: Quaternion; // camera -> world
  fov: number; // degrees, vertical field of view
}

const X_AXIS = new Vector3(1, 0, 0);
const Y_AXIS = new Vector3(0, 1, 0);
const Z_AXIS = new Vector3(0, 0, 1);

// Third person camera, behind the quad
const CHASE_DISTANCE = 1.4; // m behind
const CHASE_HEIGHT = 0.5; // m above
const CHASE_MIN_HEIGHT = 0.15; // m, the camera never goes under the ground
const CHASE_FOV = 60;

// First person (FPV) camera, mounted on the front of the quad
const FPV_TILT = (25 * Math.PI) / 180; // real FPV cameras are tilted up
const FPV_OFFSET = new Vector3(0.06, 0.02, 0); // m, position on the BODY frame
const FPV_FOV = 95;

// Fixed camera: a tripod on the ground that follows the quad with a zoom
export const FIXED_CAMERA_POSITION = new Vector3(6, 1.6, 6);
const FIXED_FRAMING = 2; // m of the scene that we want to see around the quad
const FIXED_MIN_FOV = 8;
const FIXED_MAX_FOV = 60;

// How fast each camera follows (1/s). undefined = rigidly attached, no delay.
const SMOOTHING: Record<CameraMode, number | undefined> = {
  chase: 5,
  fpv: undefined,
  fixed: 8,
};

function lookAt(eye: Vector3, target: Vector3): Quaternion {
  const matrix = new Matrix4().lookAt(eye, target, Y_AXIS);
  return new Quaternion().setFromRotationMatrix(matrix);
}

// Heading of the quad: where its nose points, seen from above (around +y).
function headingOf(state: QuadState): number {
  const nose = bodyToWorld(state.orientation, X_AXIS);
  return Math.atan2(-nose.z, nose.x);
}

// The pose a camera mode WANTS to have for the current state of the quad.
export function targetPose(mode: CameraMode, state: QuadState): CameraPose {
  if (mode === 'chase') {
    // Follows only the heading of the quad, so it does not roll with it
    const behind = new Vector3(-CHASE_DISTANCE, CHASE_HEIGHT, 0).applyAxisAngle(
      Y_AXIS,
      headingOf(state),
    );
    const position = state.position.clone().add(behind);
    position.y = Math.max(position.y, CHASE_MIN_HEIGHT);
    return {
      position,
      orientation: lookAt(position, state.position),
      fov: CHASE_FOV,
    };
  }

  if (mode === 'fpv') {
    // camera -> body: the camera axes (right, up, back) are the body axes
    // (right = +z, up = +y, back = -x), which is a turn of -90° around y.
    // Then it is tilted up around the body z axis, then the body turns.
    const orientation = state.orientation
      .clone()
      .multiply(quatFromAxisAngle(Z_AXIS, FPV_TILT))
      .multiply(quatFromAxisAngle(Y_AXIS, -Math.PI / 2));
    return {
      position: state.position.clone().add(bodyToWorld(state.orientation, FPV_OFFSET)),
      orientation,
      fov: FPV_FOV,
    };
  }

  const position = FIXED_CAMERA_POSITION.clone();
  const distance = position.distanceTo(state.position);
  const fov = (2 * Math.atan(FIXED_FRAMING / distance) * 180) / Math.PI;
  return {
    position,
    orientation: lookAt(position, state.position),
    fov: Math.min(Math.max(fov, FIXED_MIN_FOV), FIXED_MAX_FOV),
  };
}

// Holds the current camera mode and smooths the movement of the camera.
export class CameraRig {
  mode: CameraMode = 'chase';
  private pose: CameraPose | undefined = undefined;

  nextMode() {
    const index = CAMERA_MODES.indexOf(this.mode);
    this.mode = CAMERA_MODES[(index + 1) % CAMERA_MODES.length] ?? 'chase';
    this.pose = undefined; // jump to the new camera, no transition
  }

  update(state: QuadState, dt: number): CameraPose {
    const target = targetPose(this.mode, state);
    const rate = SMOOTHING[this.mode];
    if (this.pose === undefined || rate === undefined) {
      this.pose = target;
      return target;
    }
    const blend = 1 - Math.exp(-rate * dt);
    this.pose = {
      position: this.pose.position.clone().lerp(target.position, blend),
      orientation: this.pose.orientation.clone().slerp(target.orientation, blend),
      fov: this.pose.fov + (target.fov - this.pose.fov) * blend,
    };
    return this.pose;
  }
}
