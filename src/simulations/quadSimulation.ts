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
import { windInfoLines } from './windInfo';
import type { Simulation } from './types';

export class QuadSimulation implements Simulation {
  readonly title: string;
  readonly cameras = QUAD_CAMERAS;
  readonly groundOffset = GROUND_CLEARANCE;
  readonly hasRunway = false;
  readonly controlKeys = [
    'KeyW', 'KeyS', 'KeyA', 'KeyD',
    'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
  ];
  readonly help = [
    '[W/S] climb/descend   [A/D] turn left/right',
    '[Arrows] fly forward/back, bank left/right',
  ];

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

  constructor(drone: QuadDrone = loadRacingQuad()) {
    this.drone = drone;
    this.title = `quadcopter: ${drone.name}, angle mode`;
    this.partLines = droneReport(drone);
    this.params = quadParamsFromDrone(drone);
    this.flight = new FlightController(this.params);
    this.quadModel = createQuadModel(this.params);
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
  }

  handleKey() {
    // the quad has no special keys
  }

  step(pressed: ReadonlySet<string>, dt: number) {
    const targets = this.flight.update(this.vehicle, pressed, dt);
    this.time += dt;
    this.air = this.wind.at(this.time, this.vehicle.state.position.y);
    const next = stepVehicle(this.params, this.motor, this.vehicle, targets, dt, this.air);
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
    return [`Motors:   ${percent}`, ...windInfoLines(this.wind, this.air, this.vehicle.state.velocity)];
  }
}
