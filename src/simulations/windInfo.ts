import type { Vector3 } from 'three';
import { msToKmh } from '../units';
import type { Wind } from '../physics/wind';

// The lines about the wind for the text panel (both vehicles show the same).
// air: speed of the air now (world frame). velocity: speed of the vehicle (world frame).
export function windInfoLines(wind: Wind, air: Vector3, velocity: Vector3): string[] {
  const airspeed = velocity.clone().sub(air).length();
  const lines = [`Airspeed: ${airspeed.toFixed(1)} m/s (${msToKmh(airspeed).toFixed(0)} km/h)`];
  if (wind.settings.speed > 0 || wind.settings.gust > 0) {
    const horizontal = Math.hypot(air.x, air.z);
    lines.push(`Wind:     ${wind.settings.name}, now ${horizontal.toFixed(1)} m/s [N to change]`);
  } else {
    lines.push('Wind:     calm [N to change]');
  }
  return lines;
}
