import { Vector3 } from 'three';

// Wind: a steady wind plus smooth gusts.
//
// The wind is a velocity in the WORLD frame (m/s): the speed of the AIR. What
// the aerodynamics needs is the speed of the vehicle RELATIVE to the air:
// velocity - wind. A 10 m/s headwind on a plane that is "standing still" in the
// sky is a 10 m/s airflow over its wings.
//
// The gusts are a sum of sines with random phases and frequencies from 0.08 to
// 1.2 Hz (slow swells and quick bumps). It depends only on the time and on the
// seed, not on how many steps were made, so the same seed always gives the same
// wind (the tests need that) and the physics step can be any size.

export interface WindSettings {
  name: string;
  speed: number; // m/s, steady wind at 10 m of height
  fromDeg: number; // where it comes from, seen from above: 0 = from the front (+x), 90 = from the right (+z)
  gust: number; // m/s, size of the gusts (RMS: the typical bump; the biggest ones are 2 or 3 times that)
}

// Small drones feel the wind much more than big airplanes: the trainer flies at
// 12 m/s, so a 7 m/s wind is already a strong one for it.
export const WIND_PRESETS: readonly WindSettings[] = [
  { name: 'calm', speed: 0, fromDeg: 0, gust: 0 },
  { name: 'light breeze', speed: 2, fromDeg: 20, gust: 0.6 },
  { name: 'moderate wind', speed: 4, fromDeg: 20, gust: 1.2 },
  { name: 'strong wind', speed: 7, fromDeg: 20, gust: 2.5 },
];

const GUST_WAVES = 6; // sines per axis
const MIN_FREQUENCY = 0.08; // Hz
const MAX_FREQUENCY = 1.2; // Hz
const VERTICAL_GUST = 0.5; // the vertical gusts are weaker than the horizontal ones
const SHEAR_EXPONENT = 0.2; // power law of the wind with the height (open ground)
const MIN_SHEAR = 0.55;
const MAX_SHEAR = 1.6;

// Small, fast, repeatable random numbers (mulberry32). Math.random could not be
// repeated.
function random(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

interface Wave {
  amplitude: number;
  omega: number; // rad/s
  phase: number; // rad
}

// The wind is weaker near the ground and stronger up high (the ground slows the air).
export function windShear(height: number): number {
  const factor = Math.pow(Math.max(height, 1) / 10, SHEAR_EXPONENT);
  return Math.min(MAX_SHEAR, Math.max(MIN_SHEAR, factor));
}

export class Wind {
  readonly settings: WindSettings;
  private readonly steady: Vector3; // m/s at 10 m
  private readonly waves: Wave[][]; // [x, y, z] axes

  constructor(settings: WindSettings = WIND_PRESETS[0] as WindSettings, seed = 1) {
    this.settings = settings;
    const from = (settings.fromDeg * Math.PI) / 180;
    // The wind blows TOWARD the opposite side of where it comes from
    this.steady = new Vector3(-Math.cos(from), 0, -Math.sin(from)).multiplyScalar(settings.speed);

    const next = random(seed);
    this.waves = [0, 1, 2].map((axis) => {
      const size = settings.gust * (axis === 1 ? VERTICAL_GUST : 1);
      const raw: Wave[] = [];
      for (let i = 0; i < GUST_WAVES; i++) {
        // frequencies spread evenly on a log scale, a little jittered
        const position = (i + next()) / GUST_WAVES;
        const frequency = MIN_FREQUENCY * Math.pow(MAX_FREQUENCY / MIN_FREQUENCY, position);
        // slow swells carry more energy than quick bumps
        raw.push({ amplitude: Math.pow(frequency, -1 / 3), omega: 2 * Math.PI * frequency, phase: 2 * Math.PI * next() });
      }
      // Scale so that the RMS of the sum is exactly `size`: RMS² = sum(a²) / 2
      const rms = Math.sqrt(raw.reduce((sum, wave) => sum + wave.amplitude ** 2, 0) / 2);
      return raw.map((wave) => ({ ...wave, amplitude: (wave.amplitude * size) / rms }));
    });
  }

  // The speed of the air (m/s, world frame) at this time and at this height.
  at(time: number, height = 10): Vector3 {
    const wind = this.steady.clone();
    for (let axis = 0; axis < 3; axis++) {
      let gust = 0;
      for (const wave of this.waves[axis] as Wave[]) gust += wave.amplitude * Math.sin(wave.omega * time + wave.phase);
      if (axis === 0) wind.x += gust;
      else if (axis === 1) wind.y += gust;
      else wind.z += gust;
    }
    return wind.multiplyScalar(windShear(height));
  }
}

export const NO_WIND = new Vector3();
