import type { QuadState } from '../physics/quadcopter';

// Numbers of the whole flight, from the start (or the last reset): the "stats"
// screen of a flight controller.
export const AIRBORNE_ALTITUDE = 0.15; // m, above this the quad counts as flying

export class FlightStats {
  airTime = 0; // s with the quad in the air
  distance = 0; // m flown (the length of the path)
  maxSpeed = 0; // m/s
  maxAltitude = 0; // m
  maxThrustG = 0; // g, the hardest the motors pushed (1 g = the weight)
  maxCurrent = 0; // A
  minCellVoltage = Infinity; // V, the lowest voltage of a cell under load

  reset() {
    this.airTime = 0;
    this.distance = 0;
    this.maxSpeed = 0;
    this.maxAltitude = 0;
    this.maxThrustG = 0;
    this.maxCurrent = 0;
    this.minCellVoltage = Infinity;
  }

  // altitude: above the ground (m). Call it at every physics step.
  update(
    state: QuadState,
    altitude: number,
    thrustG: number,
    dt: number,
    battery?: { current: number; cellVoltage: number },
  ) {
    const speed = state.velocity.length();
    if (altitude > AIRBORNE_ALTITUDE) {
      this.airTime += dt;
      this.distance += speed * dt;
    }
    this.maxSpeed = Math.max(this.maxSpeed, speed);
    this.maxAltitude = Math.max(this.maxAltitude, altitude);
    this.maxThrustG = Math.max(this.maxThrustG, thrustG);
    if (battery) {
      this.maxCurrent = Math.max(this.maxCurrent, battery.current);
      this.minCellVoltage = Math.min(this.minCellVoltage, battery.cellVoltage);
    }
  }
}

// 83 s -> "1:23"
export function formatTime(seconds: number): string {
  const total = Math.max(0, Math.floor(seconds));
  return `${Math.floor(total / 60)}:${String(total % 60).padStart(2, '0')}`;
}
