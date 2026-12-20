import { describe, it, expect } from 'vitest';
import { Vector3 } from 'three';
import { flightData } from '../src/telemetry/flightData';
import type { FlightData } from '../src/telemetry/flightData';
import { TelemetryRecorder } from '../src/telemetry/recorder';
import { GROUND_CLEARANCE } from '../src/physics/ground';
import { createQuadState } from '../src/physics/quadcopter';
import { quatFromAxisAngle } from '../src/physics/rotation';

const DEG = Math.PI / 180;
const MAX_MOTOR = 3000;

function sample(overrides: Partial<FlightData> = {}): FlightData {
  return {
    altitude: 1,
    speed: 2,
    groundSpeed: 1.5,
    climbRate: 0.5,
    roll: 0,
    pitch: 0,
    heading: 0,
    throttle: 0.5,
    ...overrides,
  };
}

describe('flight data', () => {
  it('a quad resting on the ground has altitude 0 and all angles 0', () => {
    const state = createQuadState();
    state.position.set(0, GROUND_CLEARANCE, 0);
    const data = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(data.altitude).toBeCloseTo(0, 9);
    expect(data.speed).toBe(0);
    expect(data.roll).toBeCloseTo(0, 9);
    expect(data.pitch).toBeCloseTo(0, 9);
    expect(data.heading).toBeCloseTo(0, 9);
  });

  it('speed is the length of the velocity, ground speed ignores the vertical part', () => {
    const state = createQuadState();
    state.velocity.set(3, 4, 12);
    const data = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(data.speed).toBeCloseTo(13, 9);
    expect(data.groundSpeed).toBeCloseTo(Math.hypot(3, 12), 9);
    state.velocity.set(0, -2, 0);
    const falling = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(falling.climbRate).toBe(-2);
    expect(falling.groundSpeed).toBe(0);
  });

  it('pitching the nose up by 20 deg gives pitch +20 deg', () => {
    const state = createQuadState();
    // nose up = turn around the body z axis (right) in the positive direction
    state.orientation = quatFromAxisAngle(new Vector3(0, 0, 1), 20 * DEG);
    const data = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(data.pitch / DEG).toBeCloseTo(20, 6);
    expect(data.roll / DEG).toBeCloseTo(0, 6);
  });

  it('banking the right side down by 30 deg gives roll +30 deg', () => {
    const state = createQuadState();
    // right side down = turn around the body x axis (nose) in the positive direction
    state.orientation = quatFromAxisAngle(new Vector3(1, 0, 0), 30 * DEG);
    const data = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(data.roll / DEG).toBeCloseTo(30, 6);
    expect(data.pitch / DEG).toBeCloseTo(0, 6);
  });

  it('turning left by 90 deg gives heading +90 deg', () => {
    const state = createQuadState();
    state.orientation = quatFromAxisAngle(new Vector3(0, 1, 0), 90 * DEG);
    const data = flightData(state, [0, 0, 0, 0], MAX_MOTOR);
    expect(data.heading / DEG).toBeCloseTo(90, 6);
  });

  it('throttle is the average motor speed over the maximum', () => {
    const state = createQuadState();
    const data = flightData(state, [1000, 2000, 1500, 1500], MAX_MOTOR);
    expect(data.throttle).toBeCloseTo(0.5, 9);
  });
});

describe('telemetry recorder', () => {
  it('takes samples only at the chosen rate', () => {
    const recorder = new TelemetryRecorder(0.05);
    const dt = 1 / 500;
    for (let i = 0; i < 500; i++) recorder.record(i * dt, sample());
    // 1 s of simulation at 20 samples per second
    expect(recorder.samples.length).toBe(20);
  });

  it('keeps only the last maxSamples samples', () => {
    const recorder = new TelemetryRecorder(0.1, 5);
    for (let i = 0; i < 20; i++) recorder.record(i * 0.1, sample({ altitude: i }));
    expect(recorder.samples.length).toBe(5);
    expect(recorder.samples[0]?.altitude).toBe(15);
    expect(recorder.samples[4]?.altitude).toBe(19);
  });

  it('clear() empties the recording and starts again at the next call', () => {
    const recorder = new TelemetryRecorder(0.1);
    recorder.record(0, sample());
    recorder.record(0.1, sample());
    recorder.clear();
    expect(recorder.samples.length).toBe(0);
    expect(recorder.record(0, sample())).toBe(true);
  });

  it('CSV has a header, one line per sample and angles in degrees', () => {
    const recorder = new TelemetryRecorder(0.1);
    recorder.record(0, sample({ altitude: 2.5, roll: 30 * DEG }));
    recorder.record(0.1, sample());
    const lines = recorder.toCsv().trim().split('\n');
    expect(lines.length).toBe(3);
    expect(lines[0]).toBe(
      'time_s,altitude_m,speed_ms,ground_speed_ms,climb_rate_ms,roll_deg,pitch_deg,heading_deg,throttle,voltage_v,current_a,drawn_mah,charge_pct,thrust_g',
    );
    const columns = (lines[1] ?? '').split(',');
    expect(columns.length).toBe(14);
    expect(columns[9]).toBe(''); // no battery in this recording: empty columns
    expect(Number(columns[1])).toBeCloseTo(2.5, 3);
    expect(Number(columns[5])).toBeCloseTo(30, 1);
  });
});
