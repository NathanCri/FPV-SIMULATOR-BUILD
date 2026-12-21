import type { Group } from 'three';
import type { Drone } from '../drones/schema';
import type { AnalogSticks } from '../control/gamepad';
import type { CameraConfig, CameraMode, Gimbal } from '../render/cameras';
import type { QuadState } from '../physics/quadcopter';
import type { Wind } from '../physics/wind';
import type { World } from '../world/collision';
import type { BatteryReading } from '../physics/battery';
import type { FlightStats } from '../telemetry/flightStats';

// The two sticks of a radio as the OSD draws them: each value -1..1, x to the right, y UP.
export interface StickDisplay {
  leftX: number; // yaw (right = turn right)
  leftY: number; // throttle (up = more)
  rightX: number; // roll (right = bank right)
  rightY: number; // pitch (up = nose down, fly forward)
}

// What the main loop needs to know about a vehicle (quad or airplane).
// The physics, the keyboard and the 3D model of each vehicle are inside it.
export interface Simulation {
  readonly title: string;
  readonly model: Group; // 3D model, already in the scene axes
  readonly cameras: CameraConfig;
  readonly mass: number; // kg
  readonly groundOffset: number; // m, height of the center of mass when on the ground
  readonly hasRunway: boolean;
  readonly controlKeys: readonly string[]; // keys the browser must not use (scroll, etc.)
  readonly help: readonly string[]; // lines shown at the bottom of the text panel
  readonly drone: Drone; // the design this vehicle was built from (the editor starts from it)
  readonly partLines: readonly string[]; // the table of parts (kg and lb), shown with [P]
  readonly state: QuadState; // position, velocity, orientation, omega (the same for both)
  readonly motorSpeeds: readonly number[]; // for the telemetry (any unit)
  readonly maxMotorSpeed: number; // value of motorSpeeds that means 100%

  readonly batteryNow?: BatteryReading; // the battery (vehicles that have one)
  readonly thrustG?: number; // g, thrust of the motors compared to the weight
  readonly flightStats?: FlightStats; // the numbers of the whole flight
  takeImpact?(): number; // m/s, the hardest hit on the ground since the last call (then it goes back to 0)
  readonly armed?: boolean; // false: the motors are stopped until the pilot arms them ([Space])
  readonly modeLabel?: string; // short name of the flight mode for the OSD (ACRO, ANGLE)
  readonly preferredCamera?: CameraMode; // the camera that goes with the current mode, if there is one
  readonly stickDisplay?: StickDisplay; // where the sticks are (for the picture of the sticks in the OSD)
  setFpvView?(on: boolean): void; // the FPV camera is the view: show only what that camera sees of the vehicle
  readonly lookActive?: boolean; // mouse look is on
  readonly lookAim?: Gimbal; // where the mouse points (yaw and pitch)
  lookMove?(dx: number, dy: number): void; // the mouse moved (pixels)
  setLookButtons?(go: boolean, back: boolean): void; // left button = fly toward the aim, right = backward
  setAnalog?(sticks: AnalogSticks | undefined): void; // game controller sticks (vehicles that support them)
  setWorld?(world: World): void; // the things the vehicle can hit (buildings, trees...); without it only the ground is there
  setWind(wind: Wind): void; // the air this vehicle flies in (the same one for all, set by main)
  reset(): void;
  handleKey(code: string): void; // keys that only this vehicle uses
  step(pressed: ReadonlySet<string>, dt: number): void; // one physics step
  updateModel(dt: number): void; // moves the 3D model to match the physics
  infoLines(): string[]; // extra lines for the text panel
}
