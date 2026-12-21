import { Vector3 } from 'three';
import { GRAVITY } from '../physics/constants';
import { FLIGHT_MODE_NAMES, FlightController } from '../control/flightController';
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
import { hoverSpeed, type QuadParams } from '../physics/quadcopter';
import type { Vehicle } from '../physics/vehicle';
import { QUAD_CAMERAS } from '../render/cameras';
import { createQuadModel, showFpvParts, spinPropellers } from '../render/quadModel';
import { Wind } from '../physics/wind';
import { CRASH_IMPACT, crashSpin, settle } from '../physics/crash';
import { EMPTY_WORLD, applyWorld } from '../world/collision';
import type { World } from '../world/collision';
import type { AnalogSticks } from '../control/gamepad';
import type { CameraMode } from '../render/cameras';
import { windInfoLines } from './windInfo';
import type { Simulation, StickDisplay } from './types';

const TILT_STEP = (5 * Math.PI) / 180;
const MIN_CAMERA_TILT = (-45 * Math.PI) / 180; // the camera can look down at the front of the frame
const MAX_CAMERA_TILT = (70 * Math.PI) / 180;
const DOWN_CAMERA_TILT = -Math.PI / 2; // [Q]: the camera looks straight down
const CAMERA_TILT_RATE = (40 * Math.PI) / 180; // rad/s with the arrows (game keys)

export class QuadSimulation implements Simulation {
  readonly cameras = { ...QUAD_CAMERAS }; // our own copy: [,] and [.] tilt this camera
  readonly groundOffset = GROUND_CLEARANCE;
  readonly hasRunway = false;
  // New drones start with the game keys when this is true (main sets it); [J] switches one drone
  static gameControlsByDefault = false;
  // New drones start with the radio keys (the pattern of the FPV games: the image the user sent) when this is true
  static radioControlsByDefault = false;
  // New drones start disarmed ([Space] arms them) when this is true
  static armingRequired = false;
  // New drones start in acro mode (the sticks ask for a turning speed) when this is true; otherwise in angle mode
  static acroByDefault = false;
  readonly controlKeys = [
    'KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyX', 'Space',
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
    if (QuadSimulation.radioControlsByDefault) this.flight.setScheme('radio');
    else if (QuadSimulation.gameControlsByDefault) this.flight.setScheme('game');
    this.flight.requireArming = QuadSimulation.armingRequired;
    this.flight.armed = !QuadSimulation.armingRequired;
    if (QuadSimulation.acroByDefault) this.flight.setMode(this.vehicle, 'acro');
  }

  // The sticks as a radio shows them (y up): pushing the pitch stick forward is nose down
  get stickDisplay(): StickDisplay {
    const sticks = this.flight.shownSticks;
    return { leftX: -sticks.yaw, leftY: sticks.throttle, rightX: sticks.roll, rightY: -sticks.pitch };
  }

  // [Q]: the FPV camera looks straight down, and [Q] again puts it back where it was (the tilt of [,] and [.])
  cameraDown = false;
  private forwardTilt = this.cameras.fpvTilt;

  private fpvView = false;
  setFpvView(on: boolean) {
    if (on === this.fpvView) return;
    this.fpvView = on;
    showFpvParts(this.quadModel, on);
  }

  get title(): string {
    const name = FLIGHT_MODE_NAMES[this.flight.mode];
    const acro = `${name} (${this.flight.rates.name} rates)${this.flight.look ? ' with the mouse' : ''}`;
    const mode = this.flight.ratesMode ? acro : this.flight.look ? 'mouse look' : name;
    return `quadcopter: ${this.name}, ${mode}`;
  }

  // The keys change with the mode: in acro the throttle is a lever
  get help(): readonly string[] {
    if (this.flight.scheme === 'radio') {
      const rates = this.flight.ratesMode;
      return [
        `[W/S] ${rates ? 'throttle' : 'climb/descend'} (let go = hover)   [A/D] yaw   [Arrows] pitch/roll   [L] mouse on/off`,
        `[Shift] precision   [X] throttle zero   [Space] arm/disarm   [ and ] mouse sensitivity${rates ? `   [T] key feel: ${this.flight.keyFeel.name}` : ''}`,
        `[1] acro  [2] angle  [3] horizon  [4] position hold  [M] next mode${rates ? '  [G] rates' : ''}`,
        '[Q] camera down   [,][.] camera tilt   [7] day  [8] night  [9] thermal  [V] next view   [J] keys',
      ];
    }
    if (this.flight.ratesMode) {
      return [
        '[Space] or [W] throttle up   [Ctrl], [Z] or [S] throttle down   [Shift] full throttle   [A/D] yaw',
        '[Arrows] pitch and roll speed (a short tap = a small turn)   [X] precision (hold)',
        '[M] angle mode (levels itself)   [G] rates   [,] [.] camera tilt',
        ...(this.flight.look
          ? ['Mouse: turns the drone (click the picture first)   [Left button] full throttle   [L] mouse off']
          : ['[L] mouse turns the drone']),
      ];
    }
    if (this.flight.scheme === 'game') {
      return [
        '[W/S] forward/back   [A/D] left/right   [Space] up   [Ctrl] or [Z] down   [X] precision (hold)',
        this.flight.look
          ? 'Mouse: turns the drone and tilts the camera (click the picture first)   [Left button] forward   [Arrows] turn/tilt too'
          : '[Left/Right arrows] turn   [Up/Down arrows] tilt the camera   [L] mouse for the camera',
        '[J] radio keys   [M] acro mode   [,] [.] camera tilt',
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
      '[M] acro mode   [L] mouse look   [,] [.] camera tilt   [J] game keys',
    ];
  }

  takeImpact(): number {
    const impact = this.impact;
    this.impact = 0;
    return impact;
  }

  get modeLabel(): string {
    const names = { acro: 'ACRO', angle: 'ANGLE', horizon: 'HORIZON', poshold: 'POS HOLD' };
    const mode = this.flight.mode === 'acro' && this.flight.look ? 'ACRO MOUSE' : this.flight.look && !this.flight.ratesMode ? 'LOOK' : names[this.flight.mode];
    const label = this.flight.precision ? `${mode} PRECISION` : mode;
    return this.flight.armed ? label : `${label}  DISARMED [SPACE]`;
  }

  // In acro the picture of the real thing is the FPV camera: main switches to it when the mode changes
  get preferredCamera(): CameraMode | undefined {
    return this.flight.ratesMode || this.flight.look ? 'fpv' : undefined;
  }

  // ---- Mouse look: main passes the mouse; the camera uses the aim ----
    // (with the radio keys the mouse is a pitch / roll stick: off at the start, [L] turns it on and off)
  mouseOn = false;
  get lookActive(): boolean {
    return this.flight.look !== undefined || (this.flight.scheme === 'radio' && this.mouseOn);
  }

  // How strong the mouse is as a stick (1 = 200 px for a full stick); [ and ] change it
  get mouseSensitivity(): number {
    return this.flight.mouse.sensitivity;
  }
  set mouseSensitivity(value: number) {
    this.flight.mouse.sensitivity = value;
  }

  get armed(): boolean {
    return this.flight.armed;
  }

  // Where the camera gimbal points: only in angle mode (in acro the camera is fixed to the drone)
  get lookAim() {
    return !this.flight.ratesMode ? this.flight.look?.aim : undefined;
  }

  lookMove(dx: number, dy: number) {
    if (this.flight.look) this.flight.look.turn(dx, dy, this.flight.precision ? 0.4 : 1);
    else if (this.flight.scheme === 'radio') this.flight.mouse.move(dx, dy);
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

  // Puts the drone in the air with the motors already turning at the hover speed (no start-up dip), for the tests and the demos
  startHovering(height: number) {
    this.vehicle.state.position.y = height;
    this.vehicle.motorSpeeds.fill(hoverSpeed(this.params));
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
    if (code === 'KeyM') {
      if (this.flight.scheme === 'radio') this.flight.nextMode(this.vehicle);
      else this.flight.toggleMode(this.vehicle);
    } else if (code === 'Digit1') this.flight.setMode(this.vehicle, 'acro');
    else if (code === 'Digit2') this.flight.setMode(this.vehicle, 'angle');
    else if (code === 'Digit3') this.flight.setMode(this.vehicle, 'horizon');
    else if (code === 'Digit4') this.flight.setMode(this.vehicle, 'poshold');
    else if (code === 'KeyQ') this.toggleCameraDown();
    else if (code === 'BracketRight') this.flight.mouse.adjust(1);
    else if (code === 'BracketLeft') this.flight.mouse.adjust(-1);
    else if (code === 'Space' && this.flight.scheme === 'radio') this.flight.toggleArmed(this.vehicle);
    else if (code === 'KeyL' && this.flight.scheme === 'radio') this.mouseOn = !this.mouseOn;
    else if (code === 'KeyL') this.flight.toggleLook(this.vehicle);
    else if (code === 'KeyG') this.flight.nextRates();
    else if (code === 'KeyT') this.flight.toggleKeyFeel();
    else if (code === 'KeyJ') this.flight.setScheme(this.flight.scheme === 'game' ? 'radio' : 'game');
    else if (code === 'Comma') this.tiltCamera(-TILT_STEP);
    else if (code === 'Period') this.tiltCamera(TILT_STEP);
  }

  // [,] and [.]: the FPV camera on the frame points lower or higher (real ones are set between 0° and 60°)
  // [Q]: forward <-> down
  private toggleCameraDown() {
    if (this.cameraDown) this.cameras.fpvTilt = this.forwardTilt;
    else {
      this.forwardTilt = this.cameras.fpvTilt;
      this.cameras.fpvTilt = DOWN_CAMERA_TILT;
    }
    this.cameraDown = !this.cameraDown;
  }

  private tiltCamera(step: number) {
    if (this.cameraDown) return; // the down camera is fixed: [Q] first
    const tilt = Math.min(Math.max(this.cameras.fpvTilt + step, MIN_CAMERA_TILT), MAX_CAMERA_TILT);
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
    // Game keys without the mouse: the arrows up / down tilt the camera on the frame
    if (this.flight.scheme === 'game' && !this.flight.ratesMode && !this.flight.look) {
      const tilt = (pressed.has('ArrowUp') ? 1 : 0) - (pressed.has('ArrowDown') ? 1 : 0);
      if (tilt !== 0) this.tiltCamera(tilt * CAMERA_TILT_RATE * dt);
    }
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
    if (this.impact > CRASH_IMPACT && this.flight.requireArming) this.flight.armed = false; // a crash stops the motors
    let state = applyGround(contact.state, dt);
    const touching = state !== next.state; // the ground, a roof, a wall...
    if (touching && !this.flight.armed) state = settle(this.params, next.state, state, dt);
    else if (contact.impact > 0) state = crashSpin(this.params, next.state, state);
    this.vehicle = { ...next, state };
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
    if (this.flight.scheme === 'radio') lines.push(`Mouse sensitivity: ${this.flight.mouse.sensitivity.toFixed(2)}  ( [ less  ] more )`);
    if (!this.flight.armed) lines.push('DISARMED: [Space] arms the motors');
    if (this.flight.precision) lines.push('Precision: on (sticks half way)');
    if (this.flight.ratesMode) lines.push(`Throttle: ${Math.round(100 * this.flight.acro.level)}%${this.flight.scheme === 'radio' ? '' : '  (Shift = full)'}`);
    if (this.flight.holdText) lines.push(`Position hold: ${this.flight.holdText}`);
    const look = this.flight.look;
    if (look && this.flight.ratesMode) {
      lines.push(`Mouse:    turns the drone${look.go ? '  FULL THROTTLE' : ''}`);
    } else if (look) {
      const yaw = Math.round((look.aim.yaw * 180) / Math.PI);
      const pitch = Math.round((look.aim.pitch * 180) / Math.PI);
      const sideways = yaw === 0 ? 'ahead' : `${Math.abs(yaw)}° ${yaw > 0 ? 'left' : 'right'}`;
      lines.push(`Mouse look: ${sideways}, ${Math.abs(pitch)}° ${pitch < 0 ? 'down' : 'up'}${look.go ? '  GOING' : look.back ? '  BACK' : ''}`);
    }
    const turn = this.flight.rates;
    if (this.flight.ratesMode) {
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
