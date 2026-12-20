import type { FlightData } from './flightData';

// One line of the recording: the time and the flight data at that moment.
export interface TelemetrySample extends FlightData {
  time: number; // s since the recording started
  voltage?: number; // V, battery (vehicles that have one)
  current?: number; // A
  drawnMah?: number; // mAh used
  charge?: number; // 0..1 left
  thrustG?: number; // thrust of the motors in g
}

// What the vehicle adds to the flight data (all optional)
export interface TelemetryExtra {
  voltage: number;
  current: number;
  drawnMah: number;
  charge: number;
  thrustG: number;
}

// CSV columns, in order. Angles are written in degrees to be easy to read.
const CSV_HEADER =
  'time_s,altitude_m,speed_ms,ground_speed_ms,climb_rate_ms,roll_deg,pitch_deg,heading_deg,throttle,voltage_v,current_a,drawn_mah,charge_pct,thrust_g';

// Records the flight data at a fixed rate (not at every physics step: 500
// samples per second would be too much) and keeps only the last few seconds.
export class TelemetryRecorder {
  samples: TelemetrySample[] = [];
  readonly sampleInterval: number; // s
  readonly maxSamples: number;
  private nextSampleTime = 0;

  constructor(
    sampleInterval = 0.05, // s, 20 samples per second
    maxSamples = 1200, // 60 s of recording at 20 samples per second
  ) {
    this.sampleInterval = sampleInterval;
    this.maxSamples = maxSamples;
  }

  // Call at every physics step with the simulation time. Returns true if it
  // took a new sample.
  record(time: number, data: FlightData, extra?: TelemetryExtra): boolean {
    // the small tolerance avoids losing a sample to rounding (0.1 + 0.2 != 0.3)
    if (time < this.nextSampleTime - 1e-9) return false;
    this.samples.push({ time, ...data, ...extra });
    if (this.samples.length > this.maxSamples) this.samples.shift();
    this.nextSampleTime = time + this.sampleInterval;
    return true;
  }

  clear() {
    this.samples = [];
    this.nextSampleTime = 0;
  }

  toCsv(): string {
    const toDeg = (rad: number): string => ((rad * 180) / Math.PI).toFixed(2);
    const rows = this.samples.map((s) =>
      [
        s.time.toFixed(3),
        s.altitude.toFixed(3),
        s.speed.toFixed(3),
        s.groundSpeed.toFixed(3),
        s.climbRate.toFixed(3),
        toDeg(s.roll),
        toDeg(s.pitch),
        toDeg(s.heading),
        s.throttle.toFixed(3),
        s.voltage?.toFixed(2) ?? '',
        s.current?.toFixed(1) ?? '',
        s.drawnMah?.toFixed(1) ?? '',
        s.charge === undefined ? '' : (100 * s.charge).toFixed(1),
        s.thrustG?.toFixed(3) ?? '',
      ].join(','),
    );
    return [CSV_HEADER, ...rows].join('\n') + '\n';
  }
}
