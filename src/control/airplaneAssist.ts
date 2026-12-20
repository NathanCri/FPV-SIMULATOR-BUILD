import { Vector3 } from 'three';
import { bodyToWorld } from '../physics/rotation';
import type { AirplaneState } from '../physics/airplane';

// "Assisted" flight (like the angle mode of the quad, or FBWB in ArduPilot):
// the sticks do not move the control surfaces directly. They ask for:
//   roll stick  -> bank angle   (centered = wings level)
//   pitch stick -> climb rate   (centered = HOLD THE ALTITUDE, whatever the throttle)
// and the assist moves the ailerons and the elevator to get it. It also
// protects the airplane from the stall: if the angle of attack gets too high
// it pushes the nose down, even if the pilot keeps pulling.
// On the ground the pitch stick just raises the nose (to take off) and the
// airplane does not fly away by itself.

export interface AssistConfig {
  maxBank: number; // rad, bank angle with the stick fully to one side
  neutralPitch: number; // rad, nose angle of cruise flight (where the altitude hold starts from)
  maxPitchUp: number; // rad, the nose never goes higher than this
  maxPitchDown: number; // rad, the nose never goes lower than this
  maxClimbRate: number; // m/s, climb (or descent) rate with the pitch stick fully pulled (or pushed)
  climbP: number; // rad of nose angle per (m/s) of climb rate error
  climbI: number; // rad of nose angle per (m/s * s) of climb rate error
  groundPitch: number; // rad, nose angle with the stick fully pulled while on the ground
  rollAngleP: number; // 1/s: desired roll rate = rollAngleP * bank error
  maxRollRate: number; // rad/s
  rollRateP: number; // aileron per (rad/s) of roll rate error
  pitchAngleP: number; // 1/s
  maxPitchRate: number; // rad/s
  pitchRateP: number; // elevator per (rad/s) of pitch rate error
  pitchIntegral: number; // elevator per (rad of error * s)
  bankCompensation: number; // elevator added per (1/cos(bank) - 1): a banked wing needs more lift
  alphaLimit: number; // rad: above this angle of attack the nose is pushed down
  alphaProtection: number; // rad/s of nose-down rate per rad above the limit
}

const DEG = Math.PI / 180;

export function createTrainerAssist(): AssistConfig {
  return {
    maxBank: 45 * DEG,
    neutralPitch: 2.5 * DEG,
    maxPitchUp: 25 * DEG,
    maxPitchDown: 25 * DEG,
    maxClimbRate: 3,
    climbP: 0.08,
    climbI: 0.03,
    groundPitch: 12 * DEG,
    rollAngleP: 3,
    maxRollRate: 2,
    rollRateP: 0.35,
    pitchAngleP: 2.5,
    maxPitchRate: 1,
    pitchRateP: 1,
    pitchIntegral: 0.3,
    bankCompensation: 1,
    alphaLimit: 7 * DEG,
    alphaProtection: 6,
  };
}

const X_AXIS = new Vector3(1, 0, 0);
const Z_AXIS = new Vector3(0, 0, 1);

const clamp = (value: number, min: number, max: number): number =>
  Math.min(max, Math.max(min, value));

export interface AssistOutput {
  aileron: number; // -1..1
  elevator: number; // -1..1, positive = nose up
  protecting: boolean; // true while the stall protection is pushing the nose down
}

export class AttitudeAssist {
  private config: AssistConfig;
  private pitchIntegral = 0;
  private climbIntegral = 0;

  constructor(config: AssistConfig = createTrainerAssist()) {
    this.config = config;
  }

  reset() {
    this.pitchIntegral = 0;
    this.climbIntegral = 0;
  }

  // rollStick: -1 (left) .. +1 (right). pitchStick: -1 (push, nose down) .. +1 (pull, nose up).
  // onGround: the airplane is on its wheels (the altitude hold is off).
  update(
    state: AirplaneState,
    rollStick: number,
    pitchStick: number,
    dt: number,
    onGround = false,
    airVelocity: Vector3 = state.velocity, // m/s, world: velocity relative to the AIR (with wind, not the ground speed)
  ): AssistOutput {
    const c = this.config;
    const nose = bodyToWorld(state.orientation, X_AXIS);
    const right = bodyToWorld(state.orientation, Z_AXIS);
    const pitch = Math.asin(clamp(nose.y, -1, 1));
    const bank = Math.asin(clamp(-right.y, -1, 1));
    const rollRate = state.omega.x;
    const pitchRate = state.omega.z;

    // Angle of attack: the air comes from below the nose
    const velocityBody = bodyToWorld(state.orientation.clone().invert(), airVelocity);
    const alpha = velocityBody.length() > 2 ? Math.atan2(-velocityBody.y, velocityBody.x) : 0;

    // ---- Roll: bank angle -> roll rate -> aileron
    const bankTarget = clamp(rollStick, -1, 1) * c.maxBank;
    const desiredRollRate = clamp(c.rollAngleP * (bankTarget - bank), -c.maxRollRate, c.maxRollRate);
    const aileron = clamp(c.rollRateP * (desiredRollRate - rollRate), -1, 1);

    // ---- Pitch: climb rate -> nose angle -> pitch rate -> elevator
    const stick = clamp(pitchStick, -1, 1);
    let pitchTarget: number;
    if (onGround) {
      // Wheels down until the pilot pulls: no climb loop, the nose goes up only on demand
      this.climbIntegral = 0;
      pitchTarget = Math.max(0, stick) * c.groundPitch;
    } else {
      const climbTarget = stick * c.maxClimbRate;
      const climbError = climbTarget - state.velocity.y;
      const unlimited = c.neutralPitch + c.climbP * climbError + c.climbI * this.climbIntegral;
      pitchTarget = clamp(unlimited, -c.maxPitchDown, c.maxPitchUp);
      // anti-windup: only integrate while the nose angle is not at its limit
      if (pitchTarget === unlimited) {
        this.climbIntegral = clamp(this.climbIntegral + climbError * dt, -10, 10);
      }
    }
    let desiredPitchRate = clamp(
      c.pitchAngleP * (pitchTarget - pitch),
      -c.maxPitchRate,
      c.maxPitchRate,
    );

    // Stall protection: too much angle of attack pushes the nose down
    const excess = alpha - c.alphaLimit;
    const protecting = excess > 0;
    if (protecting) desiredPitchRate = Math.min(desiredPitchRate, -c.alphaProtection * excess);

    const error = desiredPitchRate - pitchRate;
    if (!protecting) this.pitchIntegral += (pitchTarget - pitch) * dt;
    this.pitchIntegral = clamp(this.pitchIntegral, -1, 1);
    const cosBank = Math.max(0.5, Math.cos(bank));
    const elevator = clamp(
      c.pitchRateP * error +
        c.pitchIntegral * this.pitchIntegral +
        c.bankCompensation * (1 / cosBank - 1),
      -1,
      1,
    );

    return { aileron, elevator, protecting };
  }
}
