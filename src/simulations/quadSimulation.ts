import { Vector3 } from 'three';
import { FlightController } from '../control/flightController';
import { GROUND_CLEARANCE, applyGround } from '../physics/ground';
import { createRacingMotor } from '../physics/motors';
import { createVehicle, stepVehicle } from '../physics/vehicle';
import { loadRacingQuad } from '../drones/library';
import { droneReport } from '../drones/report';
import type { QuadDrone } from '../drones/schema';
import { quadParamsFromDrone } from '../parts/build';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';
import { QUAD_CAMERAS } from '../render/cameras';
import { createQuadModel, spinPropellers } from '../render/quadModel';
import { Wind } from '../physics/wind';
import type { AnalogSticks } from '../control/gamepad';
import type { CameraMode } from '../render/cameras';
import { windInfoLines } from './windInfo';
import type { Simulation } from './types';

export class QuadSimulation implements Simulation {
  readonly cameras = QUAD_CAMERAS;
  readonly groundOffset = GROUND_CLEARANCE;
  readonly hasRunway = false;
  readonly controlKeys = [
    'KeyW', 'KeyS', 'KeyA', 'KeyD',
    'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
  ];
  readonly name: string; // name of the drone, for the title

  // The drone (by default the file src/drones/racing-quad.json, or one made in
  // the editor): mass, inertia and motor positions come from its parts
  readonly drone: QuadDrone;
  readonly partLines: readonly string[];
  private readonly params: QuadParams;
  private readonly motor = createRacingMotor();
  private readonly flight: FlightController;
  private readonly quadModel: ReturnType<typeof createQuadModel>;
  private vehicle: Vehicle = this.newVehicle();
  private wind = new Wind();
  private air = new Vector3(); // m/s, the speed of the air now
  private time = 0; // s, since the last reset (the gusts depend on it)
  private impact = 0; // m/s, hardest landing since takeImpact()

  constructor(drone: QuadDrone = loadRacingQuad()) {
    this.drone = drone;
    this.name = drone.name;
    this.partLines = droneReport(drone);
    this.params = quadParamsFromDrone(drone);
    this.flight = new FlightController(this.params, undefined, this.motor.maxSpeed);
    this.quadModel = createQuadModel(this.params);
  }

  get title(): string {
    const mode = this.flight.mode === 'acro' ? `acro mode (${this.flight.rates.name} rates)` : 'angle mode';
    return `quadcopter: ${this.name}, ${mode}`;
  }

  // The keys change with the mode: in acro the throttle is a lever
  get help(): readonly string[] {
    if (this.flight.mode === 'acro') {
      return [
        '[W/S] throttle up/down   [Shift] full throttle   [A/D] yaw',
        '[Arrows] pitch and roll speed (a short tap = a small turn)   [X] precision (hold)',
        '[M] angle mode (levels itself)   [G] rates',
      ];
    }
    return [
      '[W/S] climb/descend   [A/D] turn left/right',
      '[Arrows] fly forward/back, bank left/right   [X] precision (hold)',
      '[M] acro mode',
    ];
  }

  takeImpact(): number {
    const impact = this.impact;
    this.impact = 0;
    return impact;
  }

  get modeLabel(): string {
    const mode = this.flight.mode === 'acro' ? 'ACRO' : 'ANGLE';
    return this.flight.precision ? `${mode} PRECISION` : mode;
  }

  // In acro the picture of the real thing is the FPV camera: main switches to it when the mode changes
  get preferredCamera(): CameraMode | undefined {
    return this.flight.mode === 'acro' ? 'fpv' : undefined;
  }

  // Sticks of a game controller (undefined = use the keyboard)
  setAnalog(sticks: AnalogSticks | undefined) {
    this.flight.analog = sticks;
  }

  get model() {
    return this.quadModel.group;
  }
  get mass() {
    return this.params.mass;
  }
  get state() {
    return this.vehicle.state;
  }
  get motorSpeeds() {
    return this.vehicle.motorSpeeds;
  }
  get maxMotorSpeed() {
    return this.motor.maxSpeed;
  }

  private newVehicle(): Vehicle {
    const vehicle = createVehicle(0); // motors stopped, quad on the ground
    vehicle.state.position.y = GROUND_CLEARANCE;
    return vehicle;
  }

  setWind(wind: Wind) {
    this.wind = wind;
  }

  reset() {
    this.vehicle = this.newVehicle();
    this.flight.reset();
    this.time = 0;
    this.impact = 0;
  }

  // [M] angle/acro, [G] rates
  handleKey(code: string) {
    if (code === 'KeyM') this.flight.toggleMode(this.vehicle);
    else if (code === 'KeyG') this.flight.nextRates();
  }

  // Where the FPV camera is looking, compared to the horizon (the camera is tilted up on the frame)
  private cameraAimLine(): string {
    const tilt = this.cameras.fpvTilt;
    const front = new Vector3(Math.cos(tilt), Math.sin(tilt), 0).applyQuaternion(this.vehicle.state.orientation);
    const angle = (Math.asin(Math.min(Math.max(front.y, -1), 1)) * 180) / Math.PI;
    if (Math.abs(angle) < 1) return 'on the horizon';
    return `${Math.abs(Math.round(angle))}° ${angle < 0 ? 'below' : 'above'} the horizon`;
  }

  step(pressed: ReadonlySet<string>, dt: number) {
    const targets = this.flight.update(this.vehicle, pressed, dt);
    this.time += dt;
    this.air = this.wind.at(this.time, this.vehicle.state.position.y);
    const next = stepVehicle(this.params, this.motor, this.vehicle, targets, dt, this.air);
    // The speed it hits the ground with (the ground stops the fall at once)
    if (next.state.position.y <= GROUND_CLEARANCE && next.state.velocity.y < 0) {
      this.impact = Math.max(this.impact, -next.state.velocity.y);
    }
    this.vehicle = { ...next, state: applyGround(next.state, dt) };
  }

  updateModel(dt: number) {
    this.quadModel.group.position.copy(this.vehicle.state.position);
    this.quadModel.group.quaternion.copy(this.vehicle.state.orientation);
    spinPropellers(this.quadModel, this.vehicle.motorSpeeds, dt);
  }

  infoLines(): string[] {
    const percent = this.vehicle.motorSpeeds
      .map((value, i) => `M${i + 1} ${Math.round((100 * value) / this.motor.maxSpeed)}%`)
      .join('  ');
    const lines = [`Motors:   ${percent}`];
    if (this.flight.precision) lines.push('Precision: on (sticks half way)');
    if (this.flight.mode === 'acro') lines.push(`Throttle: ${Math.round(100 * this.flight.acro.level)}%  (Shift = full)`);
    const turn = this.flight.rates;
    if (this.flight.mode === 'acro') {
      lines.push(`Rates:    ${turn.name}, max ${Math.round((turn.pitch.max * 180) / Math.PI)} °/s`);
      lines.push(`Camera aim: ${this.cameraAimLine()}`);
    }
    return [...lines, ...windInfoLines(this.wind, this.air, this.vehicle.state.velocity)];
  }
}
