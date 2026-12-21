// A propeller pushes less when the air already flows through it along its axis. The thrust falls about linearly with
// the axial air speed and is zero at the "pitch speed" of the propeller: pitch (m) times turns per second. So a quad
// that flies fast with its thrust pointing along its motion (a dive or a climb) pushes less and less, and a quad
// that falls, with the air coming from above... pushes a bit more. This is what holds the top speed of a real quad.

export const DEFAULT_PROPELLER_PITCH = 0.11; // m, a 5 inch propeller of about 4.3 inch pitch
const MAX_GAIN = 1.25; // in a descent the thrust grows, but not forever

// axialSpeed: m/s of the air through the propeller along the thrust direction (+ = the quad moves the way it pushes)
// motorSpeed: rad/s
export function inflowGain(axialSpeed: number, motorSpeed: number, pitch: number): number {
  if (pitch <= 0) return 1;
  const pitchSpeed = (pitch * Math.abs(motorSpeed)) / (2 * Math.PI); // m/s the propeller would move in a solid
  if (pitchSpeed < 0.5) return 1; // (the motor is stopped: no thrust to change)
  return Math.min(Math.max(1 - axialSpeed / pitchSpeed, 0), MAX_GAIN);
}

// A motor pushes k·(w² - c·w) when the air goes through the propeller (c = axial·2π / pitch). The mixer turned the
// wanted torque into speeds as if every motor pushed k·w², so the roll and pitch torques come out wrong (more and more
// with the speed). This returns the speeds that keep the thrusts of the motors in the proportions that the mixer wanted, with the average thrust that the
// propellers give anyway (the throttle stays what the pilot or the height hold asked for: the thrust still falls).
export function equalizeInflow(speeds: readonly number[], axialSpeed: number, pitch: number): number[] {
  if (pitch <= 0 || speeds.length === 0) return [...speeds];
  const c = (axialSpeed * 2 * Math.PI) / pitch;
  const wanted = speeds.map((w) => w * w); // thrust / k that the mixer asked for
  const mean = wanted.reduce((sum, value) => sum + value, 0) / speeds.length;
  const natural = speeds.reduce((sum, w) => sum + w * w - c * w, 0) / speeds.length; // what the propellers give anyway
  // Every motor gives the same share of what it was asked (the thrusts keep their proportions, so the torques that
  // were balanced stay balanced), and the sum is what the propellers give anyway.
  const share = mean > 0 ? Math.max(natural / mean, 0) : 1;
  return wanted.map((value) => {
    const target = value * share;
    return (c + Math.sqrt(c * c + 4 * target)) / 2;
  });
}
