import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import {
  BATTERY_ENABLED,
  Battery,
  CRITICAL_CELL_VOLTAGE,
  LOW_CELL_VOLTAGE,
  cellVoltageAtCharge,
  createRacingBattery,
  propellerPower,
} from '../src/physics/battery';
import { PHYSICS_DT } from '../src/physics/constants';
import { createRacingQuad, hoverSpeed } from '../src/physics/quadcopter';
import { AIRBORNE_ALTITUDE, FlightStats, formatTime } from '../src/telemetry/flightStats';
import { createQuadState } from '../src/physics/quadcopter';
import { TelemetryRecorder } from '../src/telemetry/recorder';
import { QuadSimulation } from '../src/simulations/quadSimulation';
import { osdBatteryText } from '../src/render/osd';

const quad = createRacingQuad();
const HOVER_POWER = propellerPower(quad.torqueCoeff, new Array<number>(4).fill(hoverSpeed(quad)));
const FULL_POWER = propellerPower(quad.torqueCoeff, new Array<number>(4).fill(3000));

function drain(battery: Battery, power: number, seconds: number) {
  for (let t = 0; t < seconds; t += 0.01) battery.step(power, 0.01);
}

describe('battery: the voltage of the cells', () => {
  it('a full cell has 4.2 V, an empty one 3.0 V, and it only goes down', () => {
    expect(cellVoltageAtCharge(1)).toBeCloseTo(4.2, 9);
    expect(cellVoltageAtCharge(0)).toBeCloseTo(3.0, 9);
    let last = Infinity;
    for (let c = 1; c >= 0; c -= 0.05) {
      const v = cellVoltageAtCharge(c);
      expect(v).toBeLessThanOrEqual(last + 1e-12);
      last = v;
    }
  });

  it('the middle of the curve is flat and the end falls off a cliff', () => {
    expect(cellVoltageAtCharge(0.7) - cellVoltageAtCharge(0.3)).toBeLessThan(0.25);
    expect(cellVoltageAtCharge(0.15) - cellVoltageAtCharge(0)).toBeGreaterThan(0.5);
  });

  it('values outside 0..1 are held at the ends', () => {
    expect(cellVoltageAtCharge(2)).toBe(4.2);
    expect(cellVoltageAtCharge(-1)).toBe(3.0);
  });
});

describe('battery: current, sag and charge', () => {
  it('a new pack: 4S, 16.8 V, full', () => {
    const battery = new Battery();
    expect(battery.charge).toBe(1);
    expect(battery.openCircuitVoltage).toBeCloseTo(16.8, 6);
    expect(battery.reading().drawnMah).toBe(0);
  });

  it('power balance: voltage x current = power asked (motors / efficiency + electronics)', () => {
    const battery = new Battery();
    const reading = battery.step(HOVER_POWER, 0.01);
    const wanted = HOVER_POWER / battery.spec.efficiency + battery.spec.idlePower;
    expect(reading.voltage * reading.current).toBeCloseTo(wanted, 2);
  });

  it('hover takes a few amps (a 5 inch quad: 6 to 10 A)', () => {
    const reading = new Battery().step(HOVER_POWER, 0.01);
    expect(reading.current).toBeGreaterThan(5);
    expect(reading.current).toBeLessThan(11);
  });

  it('the voltage sags with the current: more power, less voltage', () => {
    const battery = new Battery();
    const light = battery.step(HOVER_POWER, 0.001);
    const heavy = battery.step(FULL_POWER, 0.001);
    expect(heavy.voltage).toBeLessThan(light.voltage - 1);
    expect(heavy.current).toBeGreaterThan(5 * light.current);
    // sag = current x resistance
    expect(battery.openCircuitVoltage - heavy.voltage).toBeCloseTo(heavy.current * battery.spec.resistance, 6);
  });

  it('the current never goes over the limit of the pack', () => {
    const reading = new Battery().step(1e6, 0.001);
    expect(reading.current).toBeLessThanOrEqual(createRacingBattery().maxCurrent + 1e-9);
    expect(Number.isFinite(reading.voltage)).toBe(true);
  });

  it('charge used = current x time (mAh)', () => {
    const battery = new Battery();
    const reading = battery.step(HOVER_POWER, 36); // one step of 36 s (at the same current)
    expect(reading.drawnMah).toBeCloseTo((reading.current * 36) / 3.6, 6);
    expect(reading.charge).toBeCloseTo(1 - reading.drawnMah / 1300, 9);
  });

  it('the voltage at rest falls as the charge is used', () => {
    const battery = new Battery();
    const before = battery.openCircuitVoltage;
    drain(battery, HOVER_POWER, 120);
    expect(battery.openCircuitVoltage).toBeLessThan(before);
    expect(battery.charge).toBeLessThan(1);
    expect(battery.charge).toBeGreaterThan(0.7);
  });

  it('hovering lasts several minutes, flying hard only a few', () => {
    const hover = new Battery();
    let hoverTime = 0;
    while (hover.charge > 0.2 && hoverTime < 3600) {
      hover.step(HOVER_POWER, 0.5);
      hoverTime += 0.5;
    }
    const hard = new Battery();
    let hardTime = 0;
    while (hard.charge > 0.2 && hardTime < 3600) {
      hard.step(0.4 * FULL_POWER, 0.5);
      hardTime += 0.5;
    }
    expect(hoverTime).toBeGreaterThan(5 * 60);
    expect(hoverTime).toBeLessThan(15 * 60);
    expect(hardTime).toBeLessThan(hoverTime / 2);
  });

  it('the charge never goes below zero, and reset() makes it full again', () => {
    const battery = new Battery();
    drain(battery, FULL_POWER, 120);
    expect(battery.charge).toBe(0);
    battery.reset();
    expect(battery.charge).toBe(1);
    expect(battery.reading().current).toBe(0);
  });

  it('warns when the cells are low and again when they are almost empty', () => {
    const battery = new Battery();
    expect(battery.reading().low).toBe(false);
    let low = -1;
    let critical = -1;
    for (let t = 0; t < 3600 && critical < 0; t += 1) {
      const reading = battery.step(HOVER_POWER * 3, 1);
      if (reading.low && low < 0) low = t;
      if (reading.critical && critical < 0) critical = t;
    }
    expect(low).toBeGreaterThan(0);
    expect(critical).toBeGreaterThan(low);
    expect(LOW_CELL_VOLTAGE).toBeGreaterThan(CRITICAL_CELL_VOLTAGE);
  });
});

describe('battery: how fast the motors can go', () => {
  it('a full pack gives the motors all they ask for', () => {
    expect(new Battery().speedLimit(FULL_POWER)).toBeGreaterThan(0.98);
  });

  it('a pack that is half empty has less punch', () => {
    const battery = new Battery();
    const fresh = battery.speedLimit(FULL_POWER);
    drain(battery, HOVER_POWER * 2, 180);
    expect(battery.charge).toBeLessThan(0.7);
    expect(battery.speedLimit(FULL_POWER)).toBeLessThan(fresh);
    expect(battery.speedLimit(FULL_POWER)).toBeGreaterThan(0.85); // but it is still strong
  });

  it('an empty pack cannot even hover: the limit goes below the hover speed', () => {
    const battery = new Battery();
    drain(battery, FULL_POWER, 400);
    expect(battery.charge).toBe(0);
    expect(battery.speedLimit(FULL_POWER) * 3000).toBeLessThan(hoverSpeed(quad));
  });

  it('with no power asked there is no limit', () => {
    expect(new Battery().speedLimit(0)).toBe(1);
  });
});

describe('battery in the quad simulation', () => {
  // The battery is off by default (BATTERY_ENABLED): these tests turn it on
  const newSim = () => {
    const sim = new QuadSimulation();
    sim.batteryEnabled = true;
    return sim;
  };
  function run(sim: QuadSimulation, keys: string[], seconds: number) {
    const pressed = new Set(keys);
    for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
  }

  it('on the ground with the motors stopped only the electronics draw current', () => {
    const sim = newSim();
    sim.handleKey('KeyM'); // acro: motors stopped
    run(sim, [], 1);
    expect(sim.batteryNow!.current).toBeLessThan(1);
    expect(sim.batteryNow!.charge).toBeGreaterThan(0.999);
  });

  it('flying uses the battery and the panel shows it', () => {
    const sim = newSim();
    run(sim, ['KeyW'], 4);
    run(sim, [], 4);
    expect(sim.batteryNow!.drawnMah).toBeGreaterThan(5);
    expect(sim.batteryNow!.current).toBeGreaterThan(3);
    const panel = sim.infoLines().join('\n');
    expect(panel).toMatch(/Battery: +1[0-6]\.\d V/);
    expect(panel).toMatch(/Thrust: +\d\.\d\d g/);
    expect(panel).toMatch(/Flight: +0:0\d in the air/);
  });

  it('thrust is 1 g in a hover', () => {
    const sim = newSim();
    run(sim, ['KeyW'], 3);
    run(sim, ['KeyS'], 1.2);
    run(sim, [], 3);
    expect(Math.abs(sim.thrustG - 1)).toBeLessThan(0.2);
  });

  it('a new drone (R) has a full battery and clean stats', () => {
    const sim = newSim();
    run(sim, ['KeyW'], 5);
    expect(sim.batteryNow!.drawnMah).toBeGreaterThan(0);
    sim.reset();
    expect(sim.batteryNow!.drawnMah).toBe(0);
    expect(sim.batteryNow!.charge).toBe(1);
    expect(sim.flightStats.airTime).toBe(0);
    expect(sim.flightStats.maxAltitude).toBe(0);
  });

  it('when the battery is empty the quad falls', () => {
    const sim = newSim();
    run(sim, ['KeyW'], 4);
    // empty the pack at once
    const battery = (sim as unknown as { battery: Battery }).battery;
    battery.step(FULL_POWER, 3600);
    expect(battery.charge).toBe(0);
    let fastest = 0;
    for (let i = 0; i < Math.round(5 / PHYSICS_DT); i++) {
      sim.step(new Set(), PHYSICS_DT);
      fastest = Math.min(fastest, sim.state.velocity.y);
    }
    expect(fastest).toBeLessThan(-6); // falling fast, nothing holds it up
  });

  it('a pack with a full charge flies the same as before: full throttle is not limited', () => {
    const sim = newSim();
    sim.handleKey('KeyM');
    run(sim, ['ShiftLeft', 'KeyW'], 2);
    expect(sim.thrustG).toBeGreaterThan(3);
  });
});

describe('flight stats and telemetry', () => {
  it('formatTime: minutes and seconds', () => {
    expect(formatTime(0)).toBe('0:00');
    expect(formatTime(83.9)).toBe('1:23');
    expect(formatTime(600)).toBe('10:00');
    expect(formatTime(-5)).toBe('0:00');
  });

  it('counts the time in the air, the distance and the records', () => {
    const stats = new FlightStats();
    const state = createQuadState();
    state.velocity.set(10, 0, 0);
    stats.update(state, 0, 1, 1); // on the ground: time and distance do not count
    expect(stats.airTime).toBe(0);
    expect(stats.distance).toBe(0);
    expect(stats.maxSpeed).toBe(10);
    stats.update(state, AIRBORNE_ALTITUDE + 1, 2.5, 2, { current: 40, cellVoltage: 3.6 });
    stats.update(state, 3, 1, 1, { current: 10, cellVoltage: 3.9 });
    expect(stats.airTime).toBe(3);
    expect(stats.distance).toBe(30);
    expect(stats.maxAltitude).toBe(3);
    expect(stats.maxThrustG).toBe(2.5);
    expect(stats.maxCurrent).toBe(40);
    expect(stats.minCellVoltage).toBe(3.6);
    stats.reset();
    expect(stats.airTime).toBe(0);
    expect(stats.minCellVoltage).toBe(Infinity);
  });

  it('the CSV has the battery columns when the recording has a battery', () => {
    const recorder = new TelemetryRecorder(0.1);
    const data = { altitude: 1, speed: 2, groundSpeed: 1, climbRate: 0, roll: 0, pitch: 0, heading: 0, throttle: 0.5 };
    recorder.record(0, data, { voltage: 15.6, current: 12.34, drawnMah: 56.7, charge: 0.9, thrustG: 1.1 });
    const columns = (recorder.toCsv().trim().split('\n')[1] ?? '').split(',');
    expect(columns.slice(9)).toEqual(['15.60', '12.3', '56.7', '90.0', '1.100']);
  });

  it('the OSD line: voltage, current, mAh and time; it blinks a warning when the battery is low', () => {
    const ok = new Battery().step(HOVER_POWER, 0.01);
    const text = osdBatteryText(ok, 83);
    expect(text).toContain('V/c');
    expect(text).toContain('mAh');
    expect(text).toContain('1:23');
    expect(text).not.toContain('LOW');
    const low = { ...ok, low: true };
    expect(osdBatteryText(low, 0, true)).toContain('LOW BATTERY');
    expect(osdBatteryText(low, 0, false)).not.toContain('LOW BATTERY');
    expect(osdBatteryText({ ...low, critical: true }, 0, true)).toContain('BATTERY EMPTY');
    expect(new Vector3().length()).toBe(0);
  });
});

describe('the battery is off by default', () => {
  it('no battery numbers anywhere, but the thrust and flight stats stay', () => {
    expect(BATTERY_ENABLED).toBe(false);
    const sim = new QuadSimulation();
    const pressed = new Set(['KeyW']);
    for (let i = 0; i < 500 * 3; i++) sim.step(pressed, PHYSICS_DT);
    expect(sim.batteryNow).toBeUndefined();
    const panel = sim.infoLines().join('\n');
    expect(panel).not.toContain('Battery');
    expect(panel).not.toContain('mAh');
    expect(panel).toMatch(/Thrust: +\d\.\d\d g/);
    expect(panel).toContain('Flight:');
  });

  it('the motors never run out of power, however long and hard it flies', () => {
    const sim = new QuadSimulation();
    sim.handleKey('KeyM');
    const pressed = new Set(['ShiftLeft']);
    for (let i = 0; i < 500 * 120; i++) sim.step(pressed, PHYSICS_DT); // 2 minutes at full throttle
    expect(sim.thrustG).toBeGreaterThan(3);
  });
});
