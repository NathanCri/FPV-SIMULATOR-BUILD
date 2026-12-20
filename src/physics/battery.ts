// A LiPo BATTERY: it has a charge that runs out, a voltage that falls with the
// charge and a resistance inside that makes the voltage sag when the motors pull.
//
// The motors ask for a power (the propellers' torque times their speed). The
// battery gives it at the voltage that is left after the sag:
//
//     terminal voltage:  V = OCV - I·R         (OCV = open circuit voltage)
//     power drawn:       P = V·I
//   =>  I = (OCV - sqrt(OCV² - 4·R·P)) / (2·R)
//
// The pack also has a maximum current (its "C rating"). When the motors want
// more than the pack can give, the motors cannot reach full speed:
// speedLimit() is the fraction of the maximum motor speed that is still possible.
// The flight controller does not need to know: it asks for a speed, and the
// motors follow it as long as it is under the limit (like the voltage
// compensation of a real flight controller).

// The battery is OFF for now: the motors never run out of power, and the screen
// shows no battery numbers. Everything below stays ready: change this to true to turn it on.
export const BATTERY_ENABLED = false;

export interface BatterySpec {
  cells: number; // S: cells in series
  capacityAh: number; // Ah
  resistance: number; // ohm, the whole pack (cells, wires, connector)
  maxCurrent: number; // A, what the pack can give for a short time (C rating x capacity)
  efficiency: number; // 0..1, ESC + motor: electrical power -> power on the propeller shaft
  idlePower: number; // W, flight controller, camera and video transmitter
}

// 4S 1300 mAh with about 150 C, the pack of the racing quad (src/drones/racing-quad.json)
export function createRacingBattery(): BatterySpec {
  return {
    cells: 4,
    capacityAh: 1.3,
    resistance: 0.008,
    maxCurrent: 200,
    efficiency: 0.85,
    idlePower: 5,
  };
}

// Open circuit voltage of one LiPo cell by the charge left (1 = full). Points of a
// typical discharge curve: it falls fast at the start, stays flat in the middle
// and falls off a cliff at the end.
const CELL_CURVE: readonly (readonly [number, number])[] = [
  [0, 3.0],
  [0.05, 3.45],
  [0.15, 3.62],
  [0.3, 3.72],
  [0.5, 3.8],
  [0.7, 3.9],
  [0.8, 3.98],
  [0.9, 4.08],
  [1, 4.2],
];

export function cellVoltageAtCharge(charge: number): number {
  const c = Math.min(Math.max(charge, 0), 1);
  for (let i = 1; i < CELL_CURVE.length; i++) {
    const [c1, v1] = CELL_CURVE[i]!;
    const [c0, v0] = CELL_CURVE[i - 1]!;
    if (c <= c1) return v0 + ((v1 - v0) * (c - c0)) / (c1 - c0);
  }
  return 4.2;
}

export const LOW_CELL_VOLTAGE = 3.5; // V, the warning on the screen
export const CRITICAL_CELL_VOLTAGE = 3.3; // V, the pack is almost empty
// With less charge than this the pack collapses and the motors lose power
const EMPTY_BAND = 0.05;
const EMPTY_POWER = 0.15; // fraction of the motor speed that is left when the pack is empty

// What the pilot reads about the battery
export interface BatteryReading {
  voltage: number; // V, at the terminals (with the sag)
  cellVoltage: number; // V, the same per cell
  current: number; // A
  power: number; // W, taken from the battery
  drawnMah: number; // mAh used so far
  charge: number; // 0..1, what is left
  low: boolean; // true when the voltage is low: land
  critical: boolean;
}

export class Battery {
  readonly spec: BatterySpec;
  private drawn = 0; // Ah
  private current = 0; // A
  private power = 0; // W

  constructor(spec: BatterySpec = createRacingBattery()) {
    this.spec = spec;
  }

  reset() {
    this.drawn = 0;
    this.current = 0;
    this.power = 0;
  }

  get charge(): number {
    return Math.min(Math.max(1 - this.drawn / this.spec.capacityAh, 0), 1);
  }

  // V, the voltage without any current (it depends only on the charge)
  get openCircuitVoltage(): number {
    return this.spec.cells * cellVoltageAtCharge(this.charge);
  }

  // The most power (W) the pack can give right now
  maxPower(): number {
    const ocv = this.openCircuitVoltage;
    const current = Math.min(this.spec.maxCurrent, ocv / (2 * this.spec.resistance));
    return current * (ocv - current * this.spec.resistance);
  }

  // The fraction (0..1) of the maximum motor speed the pack allows.
  // fullPower: mechanical power (W) of the motors at their maximum speed (it grows with the speed
  // to the third power: a pack that gives half the power allows 79 % of the speed).
  speedLimit(fullPower: number): number {
    if (fullPower <= 0) return 1;
    const available = this.maxPower() * this.spec.efficiency;
    const byPower = Math.min(1, Math.cbrt(available / fullPower));
    const empty = EMPTY_POWER + (1 - EMPTY_POWER) * Math.min(this.charge / EMPTY_BAND, 1);
    return byPower * empty;
  }

  // The motors take this mechanical power (W) for dt seconds.
  step(mechanicalPower: number, dt: number): BatteryReading {
    const { resistance, efficiency, idlePower, maxCurrent } = this.spec;
    const ocv = this.openCircuitVoltage;
    const wanted = Math.max(mechanicalPower, 0) / efficiency + idlePower;
    // The pack cannot give more than OCV²/(4R); and the current has a limit
    const power = Math.min(wanted, (ocv * ocv) / (4 * resistance));
    const current = Math.min((ocv - Math.sqrt(ocv * ocv - 4 * resistance * power)) / (2 * resistance), maxCurrent);
    this.current = current;
    this.power = (ocv - current * resistance) * current;
    this.drawn += (current * dt) / 3600;
    return this.reading();
  }

  reading(): BatteryReading {
    const ocv = this.openCircuitVoltage;
    const voltage = ocv - this.current * this.spec.resistance;
    return {
      voltage,
      cellVoltage: voltage / this.spec.cells,
      current: this.current,
      power: this.power,
      drawnMah: this.drawn * 1000,
      charge: this.charge,
      low: ocv / this.spec.cells < LOW_CELL_VOLTAGE,
      critical: ocv / this.spec.cells < CRITICAL_CELL_VOLTAGE,
    };
  }
}

// Mechanical power (W) of the four propellers: torque x speed = kQ·w³ each
export function propellerPower(torqueCoeff: number, motorSpeeds: readonly number[]): number {
  return motorSpeeds.reduce((sum, speed) => sum + torqueCoeff * speed ** 3, 0);
}
