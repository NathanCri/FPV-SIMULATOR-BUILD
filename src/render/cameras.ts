import { Matrix4, Quaternion, Vector3 } from 'three';
import { bodyToWorld, quatFromAxisAngle, worldToBody } from '../physics/rotation';
import type { QuadState } from '../physics/quadcopter';
import { CAMERA_EFFECT_LEVELS, CameraDynamics, EFFECT_SCALE, NO_OFFSETS } from './cameraDynamics';
import type { CameraEffects, MountOffsets } from './cameraDynamics';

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
  chasePitchFollow: number; // 0..1, how much the chase camera swings with the pitch of the vehicle
  chaseRollFollow: number; // 0..1, how much the chase camera banks with the vehicle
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
  chasePitchFollow: 0.55,
  chaseRollFollow: 0.3,
  fpvOffset: new Vector3(0.06, 0.02, 0),
  fpvTilt: (25 * Math.PI) / 180,
  fpvFov: 105,
  fixedPosition: new Vector3(6, 1.6, 6),
  fixedFraming: 2,
};

export const PLANE_CAMERAS: CameraConfig = {
  chaseDistance: 3.5,
  chaseHeight: 0.9,
  chaseMinHeight: 0.3,
  chaseFov: 65,
  chaseRate: 12, // the airplane is fast: a loose camera would stay far behind
  chasePitchFollow: 0.6,
  chaseRollFollow: 0.25,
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

// How much the chase camera swings with the vehicle (rad). With no argument the camera
// only follows the heading, like in the first versions.
export interface ChaseFollow {
  pitch: number; // positive = nose up
  roll: number; // positive = right side down
}
export const NO_FOLLOW: ChaseFollow = { pitch: 0, roll: 0 };

// Pitch and roll of the vehicle (rad)
export function pitchAndRoll(state: QuadState): ChaseFollow {
  const nose = bodyToWorld(state.orientation, X_AXIS);
  const right = bodyToWorld(state.orientation, Z_AXIS);
  return { pitch: Math.asin(Math.min(Math.max(nose.y, -1), 1)), roll: Math.asin(Math.min(Math.max(-right.y, -1), 1)) };
}

// A camera on a gimbal looks where it is told, whatever the vehicle does (mouse look).
export interface Gimbal {
  yaw: number; // rad, like the heading: 0 = +x, positive = to the left
  pitch: number; // rad, positive = looking up
}

// The pose a camera mode WANTS to have for the current state of the vehicle.
// follow: the chase camera swings with the vehicle by this much (see ChaseFollow).
// mount: what the soft mount of the FPV camera does right now (see cameraDynamics).
export function targetPose(
  mode: CameraMode,
  state: QuadState,
  config: CameraConfig = QUAD_CAMERAS,
  follow: ChaseFollow = NO_FOLLOW,
  mount: MountOffsets = NO_OFFSETS,
  gimbal?: Gimbal,
): CameraPose {
  if (mode === 'chase') {
    // Follows the heading of the vehicle, and a part of its pitch and roll: when the nose
    // goes up the camera goes down behind it and looks up; it banks a little in the turns.
    const behind = new Vector3(-config.chaseDistance, config.chaseHeight, 0)
      .applyAxisAngle(Z_AXIS, follow.pitch)
      .applyAxisAngle(Y_AXIS, headingOf(state));
    const position = state.position.clone().add(behind);
    position.y = Math.max(position.y, config.chaseMinHeight);
    // the camera looks along -z: banking is a turn around that axis
    const orientation = lookAt(position, state.position).multiply(
      quatFromAxisAngle(Z_AXIS, -follow.roll),
    );
    return { position, orientation, fov: config.chaseFov };
  }

  if (mode === 'fpv') {
    // camera -> body: the camera axes (right, up, back) are the body axes
    // (right = +z, up = +y, back = -x), which is a turn of -90° around y.
    // Then it is tilted up around the body z axis, then the body turns.
    // With a gimbal the camera does not follow the frame: it follows the yaw and pitch it is given (and
    // never rolls), so the horizon stays level. The soft mount still moves it a little.
    const base = gimbal
      ? quatFromAxisAngle(Y_AXIS, gimbal.yaw).multiply(quatFromAxisAngle(Z_AXIS, gimbal.pitch - config.fpvTilt))
      : state.orientation.clone();
    const orientation = base
      .multiply(quatFromAxisAngle(X_AXIS, mount.roll))
      .multiply(quatFromAxisAngle(Z_AXIS, config.fpvTilt + mount.pitch))
      .multiply(quatFromAxisAngle(Y_AXIS, -Math.PI / 2));
    const offset = config.fpvOffset.clone().add(new Vector3(0, mount.lift, 0));
    return {
      position: state.position.clone().add(bodyToWorld(state.orientation, offset)),
      orientation,
      fov: config.fpvFov + mount.fovAdd,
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

// What the main loop tells the camera each frame, besides the state of the vehicle.
export interface CameraInputs {
  simDt?: number; // s of simulated time in this frame (0 when paused). Default: dt
  throttle?: number; // 0..1, average speed of the motors. Default 0
  gimbal?: Gimbal; // the FPV camera looks where the mouse points (mouse look)
}

const MAX_CHASE_STRETCH = 6; // the chase camera is never farther than this many chase distances (only for extreme speeds)
const MAX_FOLLOW_RATE = 7; // 1/s, how fast the chase camera follows the pitch and roll

// Holds the current camera mode and smooths the movement of the camera.
export class CameraRig {
  mode: CameraMode = 'chase';
  effects: CameraEffects = 'normal';
  config: CameraConfig;
  private pose: CameraPose | undefined = undefined;
  private readonly dynamics = new CameraDynamics();
  private previousVelocity: Vector3 | undefined = undefined;
  private follow: ChaseFollow = { pitch: 0, roll: 0 };

  constructor(config: CameraConfig = QUAD_CAMERAS) {
    this.config = config;
  }

  // Use the sizes of another vehicle (the camera jumps, no transition)
  setConfig(config: CameraConfig) {
    this.config = config;
    this.pose = undefined;
  }

  setMode(mode: CameraMode) {
    if (mode === this.mode) return;
    this.mode = mode;
    this.pose = undefined;
  }

  nextEffects() {
    const index = CAMERA_EFFECT_LEVELS.indexOf(this.effects);
    this.effects = CAMERA_EFFECT_LEVELS[(index + 1) % CAMERA_EFFECT_LEVELS.length] ?? 'normal';
  }

  // The vehicle was put back at the start: forget the swings of the old flight
  reset() {
    this.dynamics.reset();
    this.previousVelocity = undefined;
    this.follow = { pitch: 0, roll: 0 };
    this.pose = undefined;
  }

  nextMode() {
    const index = CAMERA_MODES.indexOf(this.mode);
    this.mode = CAMERA_MODES[(index + 1) % CAMERA_MODES.length] ?? 'chase';
    this.pose = undefined; // jump to the new camera, no transition
  }

  update(state: QuadState, dt: number, inputs: CameraInputs = {}): CameraPose {
    const simDt = inputs.simDt ?? dt;
    // Acceleration of the vehicle (m/s2) from the change of velocity in this frame
    let accel = new Vector3();
    if (this.previousVelocity !== undefined && simDt > 0) {
      accel = worldToBody(state.orientation, state.velocity.clone().sub(this.previousVelocity).divideScalar(simDt));
    }
    this.previousVelocity = state.velocity.clone();

    const scale = EFFECT_SCALE[this.effects];
    const mount = this.dynamics.step(dt, accel, inputs.throttle ?? 0, state.velocity.length(), this.effects);

    // The chase camera follows a smoothed pitch and roll
    const now = pitchAndRoll(state);
    const follow = 1 - Math.exp(-MAX_FOLLOW_RATE * dt);
    this.follow = {
      pitch: this.follow.pitch + (now.pitch - this.follow.pitch) * follow,
      roll: this.follow.roll + (now.roll - this.follow.roll) * follow,
    };
    const swing: ChaseFollow = {
      pitch: scale * this.config.chasePitchFollow * this.follow.pitch,
      roll: scale * this.config.chaseRollFollow * this.follow.roll,
    };

    const target = targetPose(this.mode, state, this.config, swing, mount, inputs.gimbal);
    const rate =
      this.mode === 'chase' ? this.config.chaseRate : this.mode === 'fixed' ? FIXED_RATE : undefined;
    if (this.pose === undefined || rate === undefined) {
      this.pose = target;
      return target;
    }
    const blend = 1 - Math.exp(-rate * dt);
    // A camera that follows with a lag stays behind a moving vehicle by about speed / rate (4 m
    // behind a climb of 20 m/s with a rate of 5): the vehicle would leave the picture. The
    // exact lag of this smoothing is added to the target, so the camera keeps its distance.
    const lead =
      this.mode === 'chase' && dt > 0
        ? state.velocity.clone().multiplyScalar(dt / (Math.exp(rate * dt) - 1))
        : new Vector3();
    const position = this.pose.position.clone().lerp(target.position.clone().add(lead), blend);
    let orientation = target.orientation;
    if (this.mode === 'chase') {
      // never too far, whatever the vehicle does (a punch of the throttle, a crash)
      const away = position.clone().sub(state.position);
      const farthest = MAX_CHASE_STRETCH * this.config.chaseDistance;
      if (away.length() > farthest) position.copy(state.position).add(away.setLength(farthest));
      position.y = Math.max(position.y, this.config.chaseMinHeight);
      // and always looking at the vehicle: aim from the real position of the camera
      orientation = lookAt(position, state.position).multiply(quatFromAxisAngle(Z_AXIS, -swing.roll));
    }
    // (the tripod camera does not move, so it aims straight at the vehicle too)
    this.pose = {
      position,
      orientation,
      fov: this.pose.fov + (target.fov - this.pose.fov) * blend,
    };
    return this.pose;
  }
}
