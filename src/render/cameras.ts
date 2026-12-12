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

// Sizes of the three cameras. A quad and an airplane need different ones: the
// airplane is faster, bigger, and the camera has to stay farther.
export interface CameraConfig {
  chaseDistance: number; // m behind the vehicle
  chaseHeight: number; // m above the vehicle
  chaseMinHeight: number; // m, the camera never goes under the ground
  chaseFov: number; // degrees
  chaseRate: number; // 1/s, how fast the chase camera follows (higher = tighter)
  fpvOffset: Vector3; // m, position of the camera on the BODY frame
  fpvTilt: number; // rad, tilt up (real FPV cameras are tilted up)
  fpvFov: number; // degrees
  fixedPosition: Vector3; // m, the tripod on the ground
  fixedFraming: number; // m of the scene that we want to see around the vehicle
}

export const QUAD_CAMERAS: CameraConfig = {
  chaseDistance: 1.4,
  chaseHeight: 0.5,
  chaseMinHeight: 0.15,
  chaseFov: 60,
  chaseRate: 5,
  fpvOffset: new Vector3(0.06, 0.02, 0),
  fpvTilt: (25 * Math.PI) / 180,
  fpvFov: 95,
  fixedPosition: new Vector3(6, 1.6, 6),
  fixedFraming: 2,
};

export const PLANE_CAMERAS: CameraConfig = {
  chaseDistance: 3.5,
  chaseHeight: 0.9,
  chaseMinHeight: 0.3,
  chaseFov: 65,
  chaseRate: 12, // the airplane is fast: a loose camera would stay far behind
  fpvOffset: new Vector3(0.3, 0.05, 0), // on the nose
  fpvTilt: 0,
  fpvFov: 90,
  fixedPosition: new Vector3(25, 1.8, 25),
  fixedFraming: 4,
};

export const FIXED_CAMERA_POSITION = QUAD_CAMERAS.fixedPosition;
const FIXED_MIN_FOV = 8;
const FIXED_MAX_FOV = 60;

// How fast the fixed camera follows (1/s). The FPV camera is rigidly attached.
const FIXED_RATE = 8;

function lookAt(eye: Vector3, target: Vector3): Quaternion {
  const matrix = new Matrix4().lookAt(eye, target, Y_AXIS);
  return new Quaternion().setFromRotationMatrix(matrix);
}

// Heading of the quad: where its nose points, seen from above (around +y).
function headingOf(state: QuadState): number {
  const nose = bodyToWorld(state.orientation, X_AXIS);
  return Math.atan2(-nose.z, nose.x);
}

// The pose a camera mode WANTS to have for the current state of the vehicle.
export function targetPose(
  mode: CameraMode,
  state: QuadState,
  config: CameraConfig = QUAD_CAMERAS,
): CameraPose {
  if (mode === 'chase') {
    // Follows only the heading of the vehicle, so it does not roll with it
    const behind = new Vector3(-config.chaseDistance, config.chaseHeight, 0).applyAxisAngle(
      Y_AXIS,
      headingOf(state),
    );
    const position = state.position.clone().add(behind);
    position.y = Math.max(position.y, config.chaseMinHeight);
    return {
      position,
      orientation: lookAt(position, state.position),
      fov: config.chaseFov,
    };
  }

  if (mode === 'fpv') {
    // camera -> body: the camera axes (right, up, back) are the body axes
    // (right = +z, up = +y, back = -x), which is a turn of -90° around y.
    // Then it is tilted up around the body z axis, then the body turns.
    const orientation = state.orientation
      .clone()
      .multiply(quatFromAxisAngle(Z_AXIS, config.fpvTilt))
      .multiply(quatFromAxisAngle(Y_AXIS, -Math.PI / 2));
    return {
      position: state.position.clone().add(bodyToWorld(state.orientation, config.fpvOffset)),
      orientation,
      fov: config.fpvFov,
    };
  }

  const position = config.fixedPosition.clone();
  const distance = position.distanceTo(state.position);
  const fov = (2 * Math.atan(config.fixedFraming / distance) * 180) / Math.PI;
  return {
    position,
    orientation: lookAt(position, state.position),
    fov: Math.min(Math.max(fov, FIXED_MIN_FOV), FIXED_MAX_FOV),
  };
}

// Holds the current camera mode and smooths the movement of the camera.
export class CameraRig {
  mode: CameraMode = 'chase';
  config: CameraConfig;
  private pose: CameraPose | undefined = undefined;

  constructor(config: CameraConfig = QUAD_CAMERAS) {
    this.config = config;
  }

  // Use the sizes of another vehicle (the camera jumps, no transition)
  setConfig(config: CameraConfig) {
    this.config = config;
    this.pose = undefined;
  }

  nextMode() {
    const index = CAMERA_MODES.indexOf(this.mode);
    this.mode = CAMERA_MODES[(index + 1) % CAMERA_MODES.length] ?? 'chase';
    this.pose = undefined; // jump to the new camera, no transition
  }

  update(state: QuadState, dt: number): CameraPose {
    const target = targetPose(this.mode, state, this.config);
    const rate =
      this.mode === 'chase' ? this.config.chaseRate : this.mode === 'fixed' ? FIXED_RATE : undefined;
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
