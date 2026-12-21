import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { AcroPilot, acroThrust, maxTotalThrust } from '../src/control/acro';
import { headingOf } from '../src/control/flightController';
import { mix, mixAirmode } from '../src/control/mixer';
import { DEFAULT_RATE_PROFILE, RATE_PROFILES, stickToRate } from '../src/control/rates';
import { GRAVITY, PHYSICS_DT } from '../src/physics/constants';
import { createRacingMotor } from '../src/physics/motors';
import { createRacingQuad, thrustAndTorque, withAirDrag } from '../src/physics/quadcopter';
import { bodyToWorld, quatFromAxisAngle } from '../src/physics/rotation';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;
const params = withAirDrag(createRacingQuad());
const MAX_SPEED = createRacingMotor().maxSpeed;
const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);

describe('rate curves', () => {
  const freestyle = RATE_PROFILES[DEFAULT_RATE_PROFILE]!;

  it('a centered stick is no rotation, a full stick is the maximum rate', () => {
    expect(stickToRate(freestyle.pitch, 0)).toBe(0);
    expect(stickToRate(freestyle.pitch, 1)).toBeCloseTo(freestyle.pitch.max, 9);
    expect(stickToRate(freestyle.pitch, -1)).toBeCloseTo(-freestyle.pitch.max, 9);
  });

  it('the stick is clamped and the curve is odd and increasing', () => {
    expect(stickToRate(freestyle.roll, 5)).toBeCloseTo(freestyle.roll.max, 9);
    let previous = -Infinity;
    for (let s = -1; s <= 1; s += 0.05) {
      const rate = stickToRate(freestyle.roll, s);
      expect(rate).toBeGreaterThan(previous);
      expect(stickToRate(freestyle.roll, -s)).toBeCloseTo(-rate, 9);
      previous = rate;
    }
  });

  it('near the middle the sensitivity is the "center" value: fine control for small moves', () => {
    const small = 0.01;
    expect(stickToRate(freestyle.pitch, small) / small).toBeCloseTo(freestyle.pitch.center, 1);
    // half stick is far less than half the maximum
    expect(stickToRate(freestyle.pitch, 0.5)).toBeLessThan(freestyle.pitch.max * 0.3);
  });

  it('the profiles go from smooth to race and a flip is possible with all of them at full stick', () => {
    const maxes = RATE_PROFILES.map((p) => p.pitch.max);
    expect(maxes).toEqual([...maxes].sort((a, b) => a - b));
    expect(RATE_PROFILES.map((p) => p.name)).toEqual(['smooth', 'freestyle', 'race']);
    for (const profile of RATE_PROFILES) expect(profile.pitch.max).toBeGreaterThan(300 * DEG);
  });
});

describe('the acro pilot', () => {
  it('the throttle is a lever: it stays where you leave it', () => {
    const pilot = new AcroPilot();
    const keys = new Set(['KeyW']);
    for (let t = 0; t < 1; t += 0.01) pilot.update(keys, 0.01);
    const level = pilot.level;
    expect(level).toBeGreaterThan(0.3);
    for (let t = 0; t < 2; t += 0.01) pilot.update(new Set(), 0.01);
    expect(pilot.level).toBeCloseTo(level, 9);
    for (let t = 0; t < 5; t += 0.01) pilot.update(new Set(['KeyS']), 0.01);
    expect(pilot.level).toBe(0);
    for (let t = 0; t < 10; t += 0.01) pilot.update(keys, 0.01);
    expect(pilot.level).toBe(1);
  });

  it('[Shift] is full throttle while held, then the lever is where it was', () => {
    const pilot = new AcroPilot();
    pilot.startHover();
    expect(pilot.effectiveLevel(new Set(['ShiftLeft']))).toBe(1);
    expect(pilot.effectiveLevel(new Set(['ShiftRight']))).toBe(1);
    expect(pilot.effectiveLevel(new Set())).toBe(0.5);
  });

  it('the stick moves out slowly and comes back fast', () => {
    const pilot = new AcroPilot();
    pilot.update(new Set(['ArrowDown']), 0.2); // nose up
    expect(pilot.pitch).toBeCloseTo(0.5, 9);
    for (let t = 0; t < 0.4; t += 0.01) pilot.update(new Set(['ArrowDown']), 0.01);
    expect(pilot.pitch).toBe(1);
    pilot.update(new Set(), 0.1);
    expect(pilot.pitch).toBeCloseTo(0.4, 9);
    pilot.update(new Set(['ArrowUp']), 0.1); // the other way: fast through the middle
    expect(pilot.pitch).toBeLessThan(0);
  });

  it('the middle of the lever is exactly the hover thrust, the top is strong but not the whole motor', () => {
    const weight = params.mass * GRAVITY;
    expect(acroThrust(params, MAX_SPEED, 0)).toBe(0);
    expect(acroThrust(params, MAX_SPEED, 0.5)).toBeCloseTo(weight, 9);
    const top = acroThrust(params, MAX_SPEED, 1);
    expect(top).toBeGreaterThan(3 * weight);
    expect(top).toBeLessThan(maxTotalThrust(params, MAX_SPEED));
    let previous = -1;
    for (let l = 0; l <= 1.0001; l += 0.05) {
      const thrust = acroThrust(params, MAX_SPEED, l);
      expect(thrust).toBeGreaterThanOrEqual(previous);
      previous = thrust;
    }
  });
});

describe('the air mode mixer', () => {
  const maxPerMotor = params.thrustCoeff * MAX_SPEED ** 2;
  const torqueOf = (speeds: number[]) => thrustAndTorque(params, speeds);

  it('with a normal command it is the same as mix()', () => {
    const command = { thrust: 8, torque: new Vector3(0.02, 0.005, -0.02) };
    const a = mix(params, command);
    const b = mixAirmode(params, command, maxPerMotor);
    for (let i = 0; i < 4; i++) expect(b[i]).toBeCloseTo(a[i]!, 9);
  });

  it('at low throttle mix() loses the turn, air mode keeps it', () => {
    const command = { thrust: 0.1, torque: new Vector3(0.05, 0, 0) };
    const plain = torqueOf(mix(params, command));
    const air = torqueOf(mixAirmode(params, command, maxPerMotor));
    expect(air.torque.x).toBeCloseTo(0.05, 6); // the turn is what the pilot asked
    expect(plain.torque.x).toBeLessThan(0.04); // mix() cuts motors at zero and gets less than that
    expect(air.force.y).toBeGreaterThan(plain.force.y); // the cost: some thrust
  });

  it('at full throttle it keeps the turn too, by taking thrust away', () => {
    const command = { thrust: 4 * maxPerMotor, torque: new Vector3(0, 0, 0.1) };
    const speeds = mixAirmode(params, command, maxPerMotor);
    for (const speed of speeds) expect(speed).toBeLessThanOrEqual(MAX_SPEED * (1 + 1e-9));
    expect(torqueOf(speeds).torque.z).toBeCloseTo(0.1, 6);
    expect(torqueOf(speeds).force.y).toBeLessThan(command.thrust);
  });

  it('a turn bigger than the motors can do is scaled down, never wrong in sign', () => {
    const command = { thrust: 6, torque: new Vector3(0, 0, 5) };
    const speeds = mixAirmode(params, command, maxPerMotor);
    for (const speed of speeds) {
      expect(speed).toBeGreaterThanOrEqual(0);
      expect(speed).toBeLessThanOrEqual(MAX_SPEED * (1 + 1e-9));
    }
    expect(torqueOf(speeds).torque.z).toBeGreaterThan(0);
  });
});

// ---- Flying it ----

function run(quad: QuadSimulation, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  const steps = Math.round(seconds / PHYSICS_DT);
  for (let i = 0; i < steps; i++) quad.step(pressed, PHYSICS_DT);
}

// A quad hovering at some height in angle mode
function hoveringAt(height: number): QuadSimulation {
  const quad = new QuadSimulation();
  quad.startHovering(height);
  run(quad, [], 1);
  return quad;
}

function nose(quad: QuadSimulation): Vector3 {
  return bodyToWorld(quad.state.orientation, X);
}
function tiltDeg(quad: QuadSimulation): number {
  return Math.acos(Math.min(1, bodyToWorld(quad.state.orientation, Y).y)) / DEG;
}
function headingDeg(quad: QuadSimulation): number {
  const n = nose(quad);
  return Math.atan2(-n.z, n.x) / DEG;
}

describe('acro mode', () => {
  it('[M] changes the mode and the title and the help lines', () => {
    const quad = hoveringAt(20);
    expect(quad.title).toContain('angle mode');
    quad.handleKey('KeyM');
    expect(quad.title).toContain('acro mode (freestyle rates)');
    expect(quad.help.join(' ')).toContain('[Shift] full throttle');
    expect(quad.infoLines().join('\n')).toContain('Throttle: 50%');
    quad.handleKey('KeyG');
    expect(quad.title).toContain('(race rates)');
    quad.handleKey('KeyM');
    expect(quad.title).toContain('angle mode');
  });

  it('switched in the air it keeps hovering: the lever starts at the hover position', () => {
    const quad = hoveringAt(20);
    quad.handleKey('KeyM');
    run(quad, [], 3);
    expect(Math.abs(quad.state.position.y - 20)).toBeLessThan(0.6);
    expect(tiltDeg(quad)).toBeLessThan(2);
  });

  it('a tap on the stick tilts it and it STAYS tilted (angle mode would level it)', () => {
    const quad = hoveringAt(40);
    quad.handleKey('KeyM');
    run(quad, ['ArrowUp'], 0.25); // nose down
    run(quad, [], 0.6);
    const tilt = tiltDeg(quad);
    expect(tilt).toBeGreaterThan(15);
    expect(quad.state.omega.length()).toBeLessThan(0.3); // it stopped turning
    run(quad, [], 0.5);
    expect(tiltDeg(quad)).toBeCloseTo(tilt, 0); // and it holds the attitude
    expect(nose(quad).y).toBeLessThan(0); // nose down: the right direction
  });

  it('full stick turns at the maximum rate of the profile', () => {
    const quad = hoveringAt(60);
    quad.handleKey('KeyM');
    run(quad, ['ArrowDown'], 0.6); // nose up: the stick is at the top after 0.4 s
    expect(quad.state.omega.z).toBeGreaterThan(11); // 700 °/s = 12.2 rad/s
    expect(quad.state.omega.z).toBeLessThan(12.5);
  });

  it('holding the stick makes a backflip by hand', () => {
    const quad = hoveringAt(80);
    quad.handleKey('KeyM');
    let turned = 0;
    const pressed = new Set(['ArrowDown']);
    for (let i = 0; i < 1.3 / PHYSICS_DT; i++) {
      quad.step(pressed, PHYSICS_DT);
      turned += quad.state.omega.z * PHYSICS_DT;
    }
    expect(turned).toBeGreaterThan(2 * Math.PI);
  });

  it('holding the other way makes a frontflip, and a side stick makes a roll, all by hand', () => {
    const turned = (key: string, axis: 'x' | 'z') => {
      const quad = hoveringAt(80);
      quad.handleKey('KeyM');
      let total = 0;
      const pressed = new Set([key]);
      for (let i = 0; i < 1.3 / PHYSICS_DT; i++) {
        quad.step(pressed, PHYSICS_DT);
        total += quad.state.omega[axis] * PHYSICS_DT;
      }
      return total;
    };
    expect(turned('ArrowUp', 'z')).toBeLessThan(-2 * Math.PI); // nose down and over
    expect(turned('ArrowRight', 'x')).toBeGreaterThan(2 * Math.PI); // roll to the right
    expect(turned('ArrowLeft', 'x')).toBeLessThan(-2 * Math.PI); // roll to the left
  });

  it('there are no flip keys: Q and Z do nothing', () => {
    const quad = hoveringAt(20);
    quad.handleKey('KeyQ');
    quad.handleKey('KeyZ');
    run(quad, [], 1);
    expect(tiltDeg(quad)).toBeLessThan(2);
    expect(quad.help.join(' ')).not.toMatch(/flip/i);
  });

  it('roll works too: right stick banks to the right (right side down)', () => {
    const quad = hoveringAt(40);
    quad.handleKey('KeyM');
    run(quad, ['ArrowRight'], 0.3);
    expect(quad.state.omega.x).toBeGreaterThan(0.5);
    run(quad, [], 0.4);
    expect(bodyToWorld(quad.state.orientation, new Vector3(0, 0, 1)).y).toBeLessThan(-0.1);
  });

  it('a 90° dive at the ground: let go of the stick a little early, it coasts to the vertical, and the throttle makes it fast', () => {
    const quad = hoveringAt(100);
    quad.handleKey('KeyM');
    const pressed = new Set(['ArrowUp']);
    let guard = 0;
    while (nose(quad).y > -Math.sin(40 * DEG) && guard++ < 2000) quad.step(pressed, PHYSICS_DT);
    run(quad, [], 0.4);
    expect(nose(quad).y).toBeLessThan(-0.95); // looking almost straight down
    expect(quad.state.omega.length()).toBeLessThan(0.5);
    run(quad, ['ShiftLeft'], 0.6); // full throttle: a power dive (later the thrust falls with the speed and the nose comes up, as it does in the air)
    expect(quad.state.velocity.length()).toBeGreaterThan(15); // the nose is down, the thrust pushes it forward, fast
    expect(nose(quad).y).toBeLessThan(-0.9); // and the nose still points down
  });

  it('[M] back to angle mode recovers from the dive and keeps the heading', () => {
    const quad = hoveringAt(120);
    run(quad, ['KeyA'], 0.4); // some heading other than zero
    run(quad, [], 1); // let the turn stop
    quad.handleKey('KeyM');
    const heading = headingDeg(quad);
    run(quad, ['ArrowUp'], 0.35);
    run(quad, [], 0.5);
    expect(tiltDeg(quad)).toBeGreaterThan(40);
    quad.handleKey('KeyM');
    run(quad, [], 2.5);
    expect(tiltDeg(quad)).toBeLessThan(3);
    const turned = Math.abs(((headingDeg(quad) - heading + 540) % 360) - 180);
    expect(turned).toBeLessThan(12);
  });

  it('takes off in acro: the lever up past the middle', () => {
    const quad = new QuadSimulation();
    quad.handleKey('KeyM');
    run(quad, [], 1);
    expect(quad.state.position.y).toBeLessThan(0.1); // lever at zero: stays on the ground
    run(quad, ['KeyW'], 3.2);
    expect(quad.state.position.y).toBeGreaterThan(0.5);
  });

  it('reset in acro puts the lever at zero on the ground', () => {
    const quad = hoveringAt(20);
    quad.handleKey('KeyM');
    quad.reset();
    run(quad, [], 1);
    expect(quad.state.position.y).toBeLessThan(0.1);
  });
});

describe('heading and camera aim', () => {
  const Z = new Vector3(0, 0, 1);

  it('the heading is where the nose points, also when the drone is tilted', () => {
    const yaw = quatFromAxisAngle(Y, 70 * DEG);
    expect(headingOf(yaw)! / DEG).toBeCloseTo(70, 6);
    const tilted = yaw.clone().multiply(quatFromAxisAngle(Z, -40 * DEG));
    expect(headingOf(tilted)! / DEG).toBeCloseTo(70, 6);
  });

  it('with the nose straight down it still knows the heading (from the top of the drone)', () => {
    const q = quatFromAxisAngle(Y, 70 * DEG).multiply(quatFromAxisAngle(Z, -90 * DEG));
    expect(headingOf(q)! / DEG).toBeCloseTo(70, 4);
    const nearly = quatFromAxisAngle(Y, -30 * DEG).multiply(quatFromAxisAngle(Z, -89.5 * DEG));
    expect(headingOf(nearly)! / DEG).toBeCloseTo(-30, 3);
    const up = quatFromAxisAngle(Y, 20 * DEG).multiply(quatFromAxisAngle(Z, 90 * DEG));
    expect(headingOf(up)! / DEG).toBeCloseTo(20, 4);
  });

  it('the camera aim line: the camera is tilted up 25° on the frame, and it follows the pitch', () => {
    const quad = hoveringAt(60);
    quad.handleKey('KeyM');
    expect(quad.infoLines().join('\n')).toContain('Camera aim: 25° above the horizon');
    // pitched forward 25°: the camera is on the horizon
    quad.state.orientation.copy(quatFromAxisAngle(Z, -25 * DEG));
    expect(quad.infoLines().join('\n')).toContain('Camera aim: on the horizon');
    // pitched forward 115°: the camera looks straight down
    quad.state.orientation.copy(quatFromAxisAngle(Z, -115 * DEG));
    expect(quad.infoLines().join('\n')).toContain('Camera aim: 90° below the horizon');
  });
});

describe('precision mode (hold X)', () => {
  it('in acro the stick only goes half way: a lot less turning speed', () => {
    const pilot = new AcroPilot();
    for (let t = 0; t < 1; t += 0.01) pilot.update(new Set(['ArrowDown']), 0.01, true);
    expect(pilot.pitch).toBeCloseTo(0.5, 9);
    const rates = RATE_PROFILES[DEFAULT_RATE_PROFILE]!;
    const precise = stickToRate(rates.pitch, pilot.pitch);
    expect(precise).toBeLessThan(stickToRate(rates.pitch, 1) * 0.25); // 162 °/s against 700 °/s
    const normal = new AcroPilot();
    for (let t = 0; t < 1; t += 0.01) normal.update(new Set(['ArrowDown']), 0.01);
    expect(normal.pitch).toBe(1);
  });

  it('the throttle lever moves slowly while it is held', () => {
    const fast = new AcroPilot();
    const slow = new AcroPilot();
    for (let t = 0; t < 1; t += 0.01) {
      fast.update(new Set(['KeyW']), 0.01);
      slow.update(new Set(['KeyW']), 0.01, true);
    }
    expect(slow.level).toBeGreaterThan(0.05);
    expect(slow.level).toBeLessThan(fast.level * 0.4);
    // the lever goes down slowly too
    slow.startHover();
    slow.update(new Set(['KeyS']), 1, true);
    expect(slow.level).toBeGreaterThan(0.38);
  });

  it('in the simulation the drone turns much slower with X, so it is easy to stop where you want', () => {
    const fastest = (keys: string[]) => {
      const quad = hoveringAt(60);
      quad.handleKey('KeyM');
      let peak = 0;
      const pressed = new Set(keys);
      for (let i = 0; i < 1 / PHYSICS_DT; i++) {
        quad.step(pressed, PHYSICS_DT);
        peak = Math.max(peak, Math.abs(quad.state.omega.z));
      }
      return peak / DEG;
    };
    const normal = fastest(['ArrowUp']);
    const precise = fastest(['ArrowUp', 'KeyX']);
    expect(normal).toBeGreaterThan(600);
    expect(precise).toBeGreaterThan(100);
    expect(precise).toBeLessThan(200);
  });

  it('in angle mode the tilt goes to 15° instead of 30°', () => {
    const quad = hoveringAt(60);
    run(quad, ['ArrowUp'], 2);
    const full = tiltDeg(quad);
    const other = hoveringAt(60);
    run(other, ['ArrowUp', 'KeyX'], 2);
    expect(full).toBeGreaterThan(27);
    expect(full).toBeLessThan(33);
    expect(tiltDeg(other)).toBeGreaterThan(13);
    expect(tiltDeg(other)).toBeLessThan(17);
  });

  it('a game controller stick is scaled too', () => {
    const quad = hoveringAt(60);
    quad.handleKey('KeyM');
    quad.setAnalog({ throttle: 0, roll: 0, pitch: 1, yaw: 0 });
    run(quad, ['KeyX'], 0.5);
    // half stick: 162 °/s, not 700 °/s
    expect(quad.state.omega.z / DEG).toBeGreaterThan(140);
    expect(quad.state.omega.z / DEG).toBeLessThan(185);
  });

  it('the screen says it, and letting go of X goes back to full sticks', () => {
    const quad = hoveringAt(60);
    quad.handleKey('KeyM');
    run(quad, ['KeyX'], 0.1);
    expect(quad.modeLabel).toBe('ACRO PRECISION');
    expect(quad.infoLines().join('\n')).toContain('Precision: on');
    expect(quad.help.join(' ')).toContain('[X] precision');
    run(quad, [], 0.1);
    expect(quad.modeLabel).toBe('ACRO');
    expect(quad.infoLines().join('\n')).not.toContain('Precision');
  });

  it('X is only a modifier: nothing else happens when it is alone', () => {
    const quad = hoveringAt(30);
    run(quad, ['KeyX'], 2);
    expect(tiltDeg(quad)).toBeLessThan(1);
    expect(Math.abs(quad.state.position.y - 30)).toBeLessThan(0.5);
  });
});
