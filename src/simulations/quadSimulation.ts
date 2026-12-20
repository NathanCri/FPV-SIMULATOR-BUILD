import { Vector3 } from 'three';
import { GRAVITY } from '../physics/constants';
import { FlightController } from '../control/flightController';
import { GROUND_CLEARANCE, applyGround } from '../physics/ground';
import { rotorGroundGains } from '../physics/groundEffect';
import { BATTERY_ENABLED, Battery, propellerPower } from '../physics/battery';
import type { BatteryReading } from '../physics/battery';
import { createRacingMotor } from '../physics/motors';
import { FlightStats, formatTime } from '../telemetry/flightStats';
import { createVehicle, stepVehicle } from '../physics/vehicle';
import { loadRacingQuad } from '../drones/library';
import { droneReport } from '../drones/report';
import type { QuadDrone } from '../drones/schema';
import { quadParamsFromDrone } from '../parts/build';
import type { QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';
import { QUAD_CAMERAS } from '../render/cameras';
import { createQuadModel, showFpvParts, spinPropellers } from '../render/quadModel';
import { Wind } from '../physics/wind';
import { EMPTY_WORLD, applyWorld } from '../world/collision';
import type { World } from '../world/collision';
import type { AnalogSticks } from '../control/gamepad';
import type { CameraMode } from '../render/cameras';
import { windInfoLines } from './windInfo';
import type { Simulation, StickDisplay } from './types';

const TILT_STEP = (5 * Math.PI) / 180;
const MAX_CAMERA_TILT = (60 * Math.PI) / 180;

export class QuadSimulation implements Simulation {
  readonly cameras = { ...QUAD_CAMERAS }; // our own copy: [,] and [.] tilt this camera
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
  private world: World = EMPTY_WORLD; // buildings, trees, cars...: what it can hit besides the ground
  private time = 0; // s, since the last reset (the gusts depend on it)
  private impact = 0; // m/s, hardest landing since takeImpact()
  batteryEnabled = BATTERY_ENABLED; // false: the motors never run out of power and no battery is shown
  private readonly battery = new Battery();
  private readonly stats = new FlightStats();
  private batteryReading: BatteryReading = this.battery.reading();
  private thrust = 0; // N, total thrust of the motors now
  private readonly fullPower: number; // W, the four propellers at full speed

  constructor(drone: QuadDrone = loadRacingQuad()) {
    this.drone = drone;
    this.name = drone.name;
    this.partLines = droneReport(drone);
    this.params = quadParamsFromDrone(drone);
    this.fullPower = propellerPower(this.params.torqueCoeff, new Array<number>(4).fill(this.motor.maxSpeed));
    this.flight = new FlightController(this.params, undefined, this.motor.maxSpeed);
    this.quadModel = createQuadModel(this.params);
  }

  // The sticks as a radio shows them (y up): pushing the pitch stick forward is nose down
  get stickDisplay(): StickDisplay {
    const sticks = this.flight.shownSticks;
    return { leftX: -sticks.yaw, leftY: sticks.throttle, rightX: sticks.roll, rightY: -sticks.pitch };
  }

  private fpvView = false;
  setFpvView(on: boolean) {
    if (on === this.fpvView) return;
    this.fpvView = on;
    showFpvParts(this.quadModel, on);
  }

  get title(): string {
    const acro = `acro mode (${this.flight.rates.name} rates)${this.flight.look ? ' with the mouse' : ''}`;
    const mode = this.flight.mode === 'acro' ? acro : this.flight.look ? 'mouse look' : 'angle mode';
    return `quadcopter: ${this.name}, ${mode}`;
  }

  // The keys change with the mode: in acro the throttle is a lever
  get help(): readonly string[] {
    if (this.flight.mode === 'acro') {
      return [
        '[W/S] throttle up/down   [Shift] full throttle   [A/D] yaw',
        '[Arrows] pitch and roll speed (a short tap = a small turn)   [X] precision (hold)',
        '[M] angle mode (levels itself)   [G] rates   [,] [.] camera tilt',
        ...(this.flight.look
          ? ['Mouse: turns the drone (click the picture first)   [Left button] full throttle   [L] mouse off']
          : ['[L] mouse turns the drone']),
      ];
    }
    if (this.flight.look) {
      return [
        'Mouse: aim the camera (click the picture first)   [Left button] fly toward the aim   [Right button] backward',
        '[W/S] climb/descend   [A/D] turn the aim   [Arrows] bank and fly   [X] fine aim (hold)',
        '[L] mouse look off   [M] acro mode',
      ];
    }
    return [
      '[W/S] climb/descend   [A/D] turn left/right',
      '[Arrows] fly forward/back, bank left/right   [X] precision (hold)',
      '[M] acro mode   [L] mouse look   [,] [.] camera tilt',
    ];
  }

  takeImpact(): number {
    const impact = this.impact;
    this.impact = 0;
    return impact;
  }

  get modeLabel(): string {
    const mode = this.flight.mode === 'acro' ? (this.flight.look ? 'ACRO MOUSE' : 'ACRO') : this.flight.look ? 'LOOK' : 'ANGLE';
    return this.flight.precision ? `${mode} PRECISION` : mode;
  }

  // In acro the picture of the real thing is the FPV camera: main switches to it when the mode changes
  get preferredCamera(): CameraMode | undefined {
    return this.flight.mode === 'acro' || this.flight.look ? 'fpv' : undefined;
  }

  // ---- Mouse look: main passes the mouse; the camera uses the aim ----
  get lookActive(): boolean {
    return this.flight.look !== undefined;
  }

  // Where the camera gimbal points: only in angle mode (in acro the camera is fixed to the drone)
  get lookAim() {
    return this.flight.mode === 'angle' ? this.flight.look?.aim : undefined;
  }

  lookMove(dx: number, dy: number) {
    this.flight.look?.turn(dx, dy, this.flight.precision ? 0.4 : 1);
  }

  setLookButtons(go: boolean, back: boolean) {
    if (!this.flight.look) return;
    this.flight.look.go = go;
    this.flight.look.back = back;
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
  get batteryNow(): BatteryReading | undefined {
    return this.batteryEnabled ? this.batteryReading : undefined;
  }
  // g: the thrust of the motors compared to the weight (1 = hover)
  get thrustG(): number {
    return this.thrust / (this.params.mass * GRAVITY);
  }
  get flightStats(): FlightStats {
    return this.stats;
  }

  private newVehicle(): Vehicle {
    const vehicle = createVehicle(0); // motors stopped, quad on the ground
    vehicle.state.position.y = GROUND_CLEARANCE;
    return vehicle;
  }

  setWorld(world: World) {
    this.world = world;
  }

  setWind(wind: Wind) {
    this.wind = wind;
  }

  reset() {
    this.vehicle = this.newVehicle();
    this.flight.reset();
    this.time = 0;
    this.impact = 0;
    this.battery.reset(); // a new drone comes with a full battery
    this.stats.reset();
    this.batteryReading = this.battery.reading();
    this.thrust = 0;
  }

  // [M] angle/acro, [G] rates
  handleKey(code: string) {
    if (code === 'KeyM') this.flight.toggleMode(this.vehicle);
    else if (code === 'KeyL') this.flight.toggleLook(this.vehicle);
    else if (code === 'KeyG') this.flight.nextRates();
    else if (code === 'Comma') this.tiltCamera(-TILT_STEP);
    else if (code === 'Period') this.tiltCamera(TILT_STEP);
  }

  // [,] and [.]: the FPV camera on the frame points lower or higher (real ones are set between 0° and 60°)
  private tiltCamera(step: number) {
    const tilt = Math.min(Math.max(this.cameras.fpvTilt + step, 0), MAX_CAMERA_TILT);
    this.cameras.fpvTilt = tilt;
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
    // The battery decides how fast the motors can go (it sags and it runs out)
    const limit = this.batteryEnabled ? this.battery.speedLimit(this.fullPower) : 1;
    const motor = { ...this.motor, maxSpeed: this.motor.maxSpeed * limit };
    const next = stepVehicle(this.params, motor, this.vehicle, targets, dt, this.air);
    if (this.batteryEnabled) this.batteryReading = this.battery.step(propellerPower(this.params.torqueCoeff, next.motorSpeeds), dt);
    this.thrust = next.motorSpeeds.reduce((sum, speed) => sum + this.params.thrustCoeff * speed * speed, 0);
    // The speed it hits the ground with (the ground stops the fall at once)
    if (next.state.position.y <= GROUND_CLEARANCE && next.state.velocity.y < 0) {
      this.impact = Math.max(this.impact, -next.state.velocity.y);
    }
    // Buildings, trees and cars first, then the ground. A hit on anything counts as a crash.
    const contact = applyWorld(next.state, this.world, dt);
    this.impact = Math.max(this.impact, contact.impact);
    this.vehicle = { ...next, state: applyGround(contact.state, dt) };
    this.stats.update(this.vehicle.state, this.vehicle.state.position.y - GROUND_CLEARANCE, this.thrustG, dt, this.batteryNow);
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
    const look = this.flight.look;
    if (look && this.flight.mode === 'acro') {
      lines.push(`Mouse:    turns the drone${look.go ? '  FULL THROTTLE' : ''}`);
    } else if (look) {
      const yaw = Math.round((look.aim.yaw * 180) / Math.PI);
      const pitch = Math.round((look.aim.pitch * 180) / Math.PI);
      const sideways = yaw === 0 ? 'ahead' : `${Math.abs(yaw)}° ${yaw > 0 ? 'left' : 'right'}`;
      lines.push(`Mouse look: ${sideways}, ${Math.abs(pitch)}° ${pitch < 0 ? 'down' : 'up'}${look.go ? '  GOING' : look.back ? '  BACK' : ''}`);
    }
    const turn = this.flight.rates;
    if (this.flight.mode === 'acro') {
      lines.push(`Rates:    ${turn.name}, max ${Math.round((turn.pitch.max * 180) / Math.PI)} °/s`);
      lines.push(`Camera aim: ${this.cameraAimLine()}`);
    }
    const battery = this.batteryNow;
    if (battery) {
      lines.push(`Battery:  ${battery.voltage.toFixed(1)} V (${battery.cellVoltage.toFixed(2)} V/cell)  ${battery.current.toFixed(0)} A  ${Math.round(100 * battery.charge)}%${battery.critical ? '  EMPTY: LAND' : battery.low ? '  LOW: LAND' : ''}`);
    }
    const stats = this.stats;
    lines.push(`Thrust:   ${this.thrustG.toFixed(2)} g${battery ? `   used ${Math.round(battery.drawnMah)} mAh` : ''}`);
    lines.push(`Flight:   ${formatTime(stats.airTime)} in the air, ${Math.round(stats.distance)} m, top ${Math.round(stats.maxSpeed * 3.6)} km/h, max alt ${stats.maxAltitude.toFixed(0)} m${battery ? `, peak ${Math.round(stats.maxCurrent)} A` : ''}`);
    const gains = rotorGroundGains(this.params, this.vehicle.state.position, this.vehicle.state.orientation, this.vehicle.state.velocity, this.air);
    const extra = (100 * (gains.reduce((sum, gain) => sum + gain, 0) / gains.length - 1));
    if (extra >= 0.5) lines.push(`Ground effect: +${extra.toFixed(0)}% thrust`);
    return [...lines, ...windInfoLines(this.wind, this.air, this.vehicle.state.velocity)];
  }
}
