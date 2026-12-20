import { Quaternion, Vector3 } from 'three';
import { AttitudeAssist } from '../control/airplaneAssist';
import { AirplanePilot, STICK_SCALE } from '../control/airplanePilot';
import {
  NO_CONTROLS,
  createAirplaneState,
  stepAirplane,
  trimLevelFlight,
} from '../physics/airplane';
import type { AirplaneParams, AirplaneState, FlightControls } from '../physics/airplane';
import { PLANE_GROUND_CLEARANCE, applyPlaneGround } from '../physics/airplaneGround';
import type { FlightStatus } from '../physics/airplaneGround';
import type { AirplaneDrone } from '../drones/schema';
import { droneReport } from '../drones/report';
import { airplaneParamsFromDrone } from '../parts/build';
import { loadTrainerPlane } from '../drones/library';
import { bodyToWorld } from '../physics/rotation';
import { PLANE_CAMERAS } from '../render/cameras';
import { Wind } from '../physics/wind';
import { windInfoLines } from './windInfo';
import { createAirplaneModel, updateAirplaneModel } from '../render/airplaneModel';
import { radToDeg } from '../units';
import type { Simulation } from './types';

const START_ALTITUDE = 25; // m, for the "start in the air" key
const STATUS_TEXT: Record<FlightStatus, string> = {
  flying: 'flying',
  landed: 'on the ground',
  crashed: 'CRASHED - press [R] or [F]',
};

export class AirplaneSimulation implements Simulation {
  readonly title: string;
  readonly cameras = PLANE_CAMERAS;
  readonly groundOffset = PLANE_GROUND_CLEARANCE;
  readonly hasRunway = true;
  readonly controlKeys = [
    'KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyX',
    'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
  ];
  readonly help = [
    '[W/S] throttle   [X] throttle 0   [A/D] rudder',
    '[Up/Down] nose down/up   [Left/Right] roll',
    '[M] assisted/manual   [F] start flying   [R] runway',
  ];

  // The drone (by default the file src/drones/trainer-plane.json, or one made in
  // the editor): mass, inertia and the positions of wings, tail and motor come from it
  readonly drone: AirplaneDrone;
  readonly partLines: readonly string[];
  private readonly plane: AirplaneParams;
  private readonly airplaneModel: ReturnType<typeof createAirplaneModel>;
  private readonly pilot = new AirplanePilot();
  private readonly assist = new AttitudeAssist();
  private protecting = false;
  // true: the sticks ask for angles and the assist moves the surfaces (easy).
  // false: the sticks move the surfaces directly (manual).
  assisted = true;
  private airplane: AirplaneState = this.onRunway();
  private status: FlightStatus = 'landed';
  private controls: FlightControls = { ...NO_CONTROLS };
  private wind = new Wind();
  private air = new Vector3(); // m/s, the speed of the air now
  private time = 0; // s, since the last reset (the gusts depend on it)

  constructor(drone: AirplaneDrone = loadTrainerPlane()) {
    this.drone = drone;
    this.title = `airplane: ${drone.name}`;
    this.partLines = droneReport(drone);
    this.plane = airplaneParamsFromDrone(drone);
    this.airplaneModel = createAirplaneModel(this.plane);
  }

  get model() {
    return this.airplaneModel.group;
  }
  get mass() {
    return this.plane.mass;
  }
  get state() {
    return this.airplane;
  }
  get motorSpeeds() {
    return [this.controls.throttle];
  }
  get maxMotorSpeed() {
    return 1;
  }

  private onRunway(): AirplaneState {
    const state = createAirplaneState();
    state.position.set(0, PLANE_GROUND_CLEARANCE, 0);
    return state;
  }

  setWind(wind: Wind) {
    this.wind = wind;
  }

  reset() {
    this.time = 0;
    this.airplane = this.onRunway();
    this.status = 'landed';
    this.pilot.reset(0);
    this.assist.reset();
    this.controls = { ...NO_CONTROLS };
  }

  // Starts already flying level, 25 m high, with the throttle that holds the speed.
  private startFlying() {
    const trim = trimLevelFlight(this.plane);
    if (!trim) return;
    this.airplane = {
      ...trim.state,
      position: new Vector3(0, START_ALTITUDE, 0),
      orientation: new Quaternion().copy(trim.state.orientation),
    };
    this.status = 'flying';
    this.pilot.reset(trim.throttle);
    this.assist.reset();
    this.controls = { ...NO_CONTROLS, throttle: trim.throttle };
  }

  handleKey(code: string) {
    if (code === 'KeyF') this.startFlying();
    if (code === 'KeyM') {
      this.assisted = !this.assisted;
      this.assist.reset();
    }
  }

  step(pressed: ReadonlySet<string>, dt: number) {
    this.time += dt;
    this.air = this.wind.at(this.time, this.airplane.position.y);
    const sticks = this.pilot.update(pressed, dt);
    if (this.assisted) {
      // The keys only ask for angles; the assist moves the ailerons and elevator
      const help = this.assist.update(
        this.airplane,
        sticks.aileron / STICK_SCALE.aileron,
        sticks.elevator / STICK_SCALE.elevator,
        dt,
        this.status !== 'flying',
        this.airVelocity(),
      );
      this.protecting = help.protecting;
      this.controls = { ...sticks, aileron: help.aileron, elevator: help.elevator };
    } else {
      this.protecting = false;
      this.controls = sticks;
    }
    const next = stepAirplane(this.plane, this.airplane, dt, this.controls, this.air);
    const ground = applyPlaneGround(next, this.status, dt);
    this.airplane = ground.state;
    this.status = ground.status;
  }

  updateModel(dt: number) {
    this.airplaneModel.group.position.copy(this.airplane.position);
    this.airplaneModel.group.quaternion.copy(this.airplane.orientation);
    updateAirplaneModel(this.airplaneModel, this.controls, dt);
  }

  // The velocity of the airplane relative to the air (world frame).
  private airVelocity(): Vector3 {
    return this.airplane.velocity.clone().sub(this.air);
  }

  // Angle of attack of the wing: the air comes from below the nose.
  private angleOfAttack(): number {
    const velocityBody = bodyToWorld(this.airplane.orientation.clone().invert(), this.airVelocity());
    if (velocityBody.length() < 1) return 0;
    return Math.atan2(-velocityBody.y, velocityBody.x);
  }

  infoLines(): string[] {
    const alpha = this.angleOfAttack();
    const wingAlpha = alpha + (this.plane.panels[0]?.incidence ?? 0);
    const stallAngle = this.plane.panels[0]?.airfoil.stallAngle ?? Infinity;
    const stalling = this.status === 'flying' && wingAlpha > stallAngle * 0.75;
    return [
      `Mode:     ${this.assisted ? 'assisted (angle)' : 'manual'}`,
      `Throttle: ${Math.round(this.controls.throttle * 100)}%`,
      `AoA:      ${radToDeg(alpha).toFixed(1)}°${stalling ? '  STALL!' : ''}${this.protecting ? '  (stall protection)' : ''}`,
      `Status:   ${STATUS_TEXT[this.status]}`,
      ...windInfoLines(this.wind, this.air, this.airplane.velocity),
    ];
  }
}
