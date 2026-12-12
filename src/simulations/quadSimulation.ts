import { FlightController } from '../control/flightController';
import { GROUND_CLEARANCE, applyGround } from '../physics/ground';
import { createRacingMotor } from '../physics/motors';
import { createVehicle, stepVehicle } from '../physics/vehicle';
import { loadRacingQuad } from '../drones/library';
import { droneReport } from '../drones/report';
import { quadParamsFromDrone } from '../parts/build';
import type { Vehicle } from '../physics/vehicle';
import { QUAD_CAMERAS } from '../render/cameras';
import { createQuadModel, spinPropellers } from '../render/quadModel';
import type { Simulation } from './types';

export class QuadSimulation implements Simulation {
  readonly title = 'quadcopter, angle mode';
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

  // The drone is the file src/drones/racing-quad.json: mass, inertia and motor
  // positions come from its parts
  private readonly drone = loadRacingQuad();
  readonly partLines = droneReport(this.drone);
  private readonly params = quadParamsFromDrone(this.drone);
  private readonly motor = createRacingMotor();
  private readonly flight = new FlightController(this.params);
  private readonly quadModel = createQuadModel(this.params);
  private vehicle: Vehicle = this.newVehicle();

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

  reset() {
    this.vehicle = this.newVehicle();
    this.flight.reset();
  }

  handleKey() {
    // the quad has no special keys
  }

  step(pressed: ReadonlySet<string>, dt: number) {
    const targets = this.flight.update(this.vehicle, pressed, dt);
    const next = stepVehicle(this.params, this.motor, this.vehicle, targets, dt);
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
    return [`Motors:   ${percent}`];
  }
}
