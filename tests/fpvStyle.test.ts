import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { AcroPilot } from '../src/control/acro';
import { BUTTON_KEYS, DEADZONE, deadzone, isMoving, sticksFromAxes } from '../src/control/gamepad';
import { PHYSICS_DT } from '../src/physics/constants';
import { bodyToWorld } from '../src/physics/rotation';
import { CameraRig } from '../src/render/cameras';
import { NO_LOOK, SHUTTER, fpvLook } from '../src/render/fpvEffects';
import { osdText } from '../src/render/osd';
import { CRASH_SPEED, LOST_TIME, RECONNECT_TIME, SignalLoss } from '../src/render/signalLoss';
import { QuadSimulation } from '../src/simulations/quadSimulation';

const DEG = Math.PI / 180;
const TILT = 25 * DEG;

function motion(omega: Vector3, velocity = new Vector3()) {
  return { omega, velocity };
}

describe('the look of the FPV picture', () => {
  it('with the effects off and no signal problem there is no effect at all', () => {
    expect(fpvLook(motion(new Vector3(5, 5, 5)), TILT, 105, 'off')).toBe(NO_LOOK);
  });

  it('standing still the picture is only bent and dark in the corners: no blur', () => {
    const look = fpvLook(motion(new Vector3()), TILT, 105, 'normal');
    expect(look.distortion).toBeGreaterThan(0.1);
    expect(look.vignette).toBeGreaterThan(0);
    expect(look.pan).toEqual([0, 0]);
    expect(Math.abs(look.rollBlur)).toBe(0);
    expect(look.zoomBlur).toBe(0);
  });

  it('a roll smears the picture around its center, the size follows the turn speed', () => {
    // a roll of 700 °/s about the nose; the camera is tilted up 25° so it turns about its own view axis a bit less
    const roll = fpvLook(motion(new Vector3(12.2, 0, 0)), TILT, 105, 'normal');
    expect(roll.rollBlur).toBeCloseTo(SHUTTER * 12.2 * Math.cos(TILT), 6);
    expect(roll.rollBlur).toBeGreaterThan(0.1);
    const half = fpvLook(motion(new Vector3(6.1, 0, 0)), TILT, 105, 'normal');
    expect(half.rollBlur).toBeCloseTo(roll.rollBlur / 2, 6);
  });

  it('a pitch smears the picture up and down, a yaw sideways', () => {
    const pitch = fpvLook(motion(new Vector3(0, 0, 12)), TILT, 105, 'normal');
    expect(Math.abs(pitch.pan[1])).toBeGreaterThan(0.05);
    expect(Math.abs(pitch.pan[0])).toBeLessThan(0.005);
    const yaw = fpvLook(motion(new Vector3(0, 8, 0)), TILT, 105, 'normal');
    expect(Math.abs(yaw.pan[0])).toBeGreaterThan(0.03);
    expect(Math.abs(yaw.pan[1])).toBeLessThan(0.005);
  });

  it('the blur has a limit, and a wider lens blurs less for the same turn', () => {
    const wild = fpvLook(motion(new Vector3(100, 100, 100)), TILT, 105, 'strong');
    expect(Math.abs(wild.pan[0])).toBeLessThanOrEqual(0.09 + 1e-9);
    expect(Math.abs(wild.pan[1])).toBeLessThanOrEqual(0.09 + 1e-9);
    expect(Math.abs(wild.rollBlur)).toBeLessThanOrEqual(0.25 + 1e-9);
    const narrow = fpvLook(motion(new Vector3(0, 0, 6)), TILT, 60, 'normal');
    const wide = fpvLook(motion(new Vector3(0, 0, 6)), TILT, 120, 'normal');
    expect(Math.abs(wide.pan[1])).toBeLessThan(Math.abs(narrow.pan[1]));
  });

  it('speed makes the picture streak from the center, up to a limit', () => {
    const slow = fpvLook(motion(new Vector3(), new Vector3(5, 0, 0)), TILT, 105, 'normal');
    const fast = fpvLook(motion(new Vector3(), new Vector3(25, 0, 0)), TILT, 105, 'normal');
    const faster = fpvLook(motion(new Vector3(), new Vector3(80, 0, 0)), TILT, 105, 'normal');
    expect(fast.zoomBlur).toBeGreaterThan(slow.zoomBlur);
    expect(faster.zoomBlur).toBeCloseTo(fast.zoomBlur, 9);
  });

  it('the levels scale the blur: subtle less, strong more', () => {
    const w = new Vector3(8, 0, 8);
    const sizes = (['subtle', 'normal', 'strong'] as const).map((level) => Math.abs(fpvLook(motion(w), TILT, 105, level).rollBlur));
    expect(sizes[0]).toBeLessThan(sizes[1]!);
    expect(sizes[1]).toBeLessThan(sizes[2]!);
  });

  it('the signal loss shows even if the other effects are off', () => {
    const look = fpvLook(motion(new Vector3()), TILT, 105, 'off', 0.8, 0);
    expect(look).not.toBe(NO_LOOK);
    expect(look.glitch).toBe(0.8);
    expect(look.pan).toEqual([0, 0]);
  });
});

describe('the video signal after a crash', () => {
  it('goes through noise, then black, then the picture again', () => {
    const signal = new SignalLoss();
    expect(signal.phase).toBe('ok');
    expect(signal.text).toBe('');
    expect(signal.trigger()).toBe(true);
    expect(signal.phase).toBe('lost');
    expect(signal.text).toBe('CAM DISCONNECTED');
    expect(signal.glitch).toBeGreaterThan(0.3);
    signal.update(LOST_TIME + 0.01);
    expect(signal.phase).toBe('reconnecting');
    expect(signal.text).toBe('CAM CONNECTED');
    expect(signal.glitch).toBe(0);
    expect(signal.black).toBeGreaterThan(0.9);
    signal.update(RECONNECT_TIME / 2);
    expect(signal.black).toBeGreaterThan(0.3);
    expect(signal.black).toBeLessThan(0.7);
    signal.update(RECONNECT_TIME);
    expect(signal.phase).toBe('ok');
    expect(signal.black).toBe(0);
    expect(signal.text).toBe('');
  });

  it('the noise gets worse in the first moments, up to the maximum', () => {
    const signal = new SignalLoss();
    signal.trigger();
    const start = signal.glitch;
    signal.update(0.3);
    expect(signal.glitch).toBe(1);
    expect(start).toBeLessThan(1);
  });

  it('a second crash right away does not restart it; later it does', () => {
    const signal = new SignalLoss();
    signal.trigger();
    signal.update(0.5);
    expect(signal.trigger()).toBe(false);
    signal.update(LOST_TIME + RECONNECT_TIME);
    expect(signal.trigger()).toBe(false); // the cooldown
    signal.update(4);
    expect(signal.trigger()).toBe(true);
  });

  it('reset clears it', () => {
    const signal = new SignalLoss();
    signal.trigger();
    signal.reset();
    expect(signal.phase).toBe('ok');
    expect(signal.trigger()).toBe(true);
  });
});

describe('the OSD line', () => {
  it('shows mode, speed in km/h, altitude, throttle and where the camera looks', () => {
    const text = osdText({ speed: 10, altitude: 12.34, throttle: 0.5, mode: 'ACRO', aim: 25.4 });
    expect(text).toBe('ACRO   SPD  36 km/h   ALT  12.3 m   THR  50%   CAM +25°');
  });

  it('does not show a negative altitude, and a camera looking down has a minus sign', () => {
    const text = osdText({ speed: 0, altitude: -0.02, throttle: 0, mode: 'ANGLE', aim: -90 });
    expect(text).toContain('ALT   0.0 m');
    expect(text).toContain('CAM -90°');
  });
});

describe('game controller sticks', () => {
  it('a small movement near the center is ignored, then it grows from zero', () => {
    expect(deadzone(0.05)).toBe(0);
    expect(deadzone(-DEADZONE)).toBe(0);
    expect(deadzone(DEADZONE + 0.0001)).toBeCloseTo(0, 3);
    expect(deadzone(1)).toBe(1);
    expect(deadzone(-1)).toBe(-1);
    expect(deadzone(0.55)).toBeCloseTo(0.5, 9);
  });

  it('mode 2: left stick is throttle and yaw, right stick is pitch and roll', () => {
    // axes: left x, left y, right x, right y (up on a stick is negative)
    const up = sticksFromAxes([0, -1, 0, 0]);
    expect(up.throttle).toBe(1);
    const leftStick = sticksFromAxes([-1, 0, 0, 0]);
    expect(leftStick.yaw).toBe(1); // stick left: turn left
    const pullBack = sticksFromAxes([0, 0, 0, 1]);
    expect(pullBack.pitch).toBe(1); // stick down: nose up
    const right = sticksFromAxes([0, 0, 1, 0]);
    expect(right.roll).toBe(1);
    expect(sticksFromAxes([0, 0, 0, 0])).toEqual({ throttle: -0, roll: 0, pitch: 0, yaw: -0 });
  });

  it('missing axes count as centered', () => {
    const sticks = sticksFromAxes([]);
    expect(isMoving(sticks)).toBe(false);
  });

  it('isMoving ignores small noise but sees a real movement', () => {
    expect(isMoving({ throttle: 0, roll: 0.1, pitch: 0, yaw: 0 })).toBe(false);
    expect(isMoving({ throttle: 0, roll: 0, pitch: -0.5, yaw: 0 })).toBe(true);
  });

  it('the buttons call the keys that already exist', () => {
    expect(BUTTON_KEYS[0]).toBe('KeyM');
    expect(BUTTON_KEYS[3]).toBe('KeyG');
    expect(BUTTON_KEYS[4]).toBeUndefined(); // no button does a flip: the pilot does it with the sticks
    expect(BUTTON_KEYS[5]).toBeUndefined();
  });

  it('in acro the throttle stick is the lever: the middle is the hover', () => {
    const pilot = new AcroPilot();
    pilot.updateAnalog({ throttle: 0, roll: 0, pitch: 0, yaw: 0 });
    expect(pilot.level).toBe(0.5);
    pilot.updateAnalog({ throttle: 1, roll: 0.3, pitch: -0.2, yaw: 0.1 });
    expect(pilot.level).toBe(1);
    expect(pilot.roll).toBe(0.3);
    expect(pilot.pitch).toBe(-0.2);
    pilot.updateAnalog({ throttle: -1, roll: 0, pitch: 0, yaw: 0 });
    expect(pilot.level).toBe(0);
  });
});

function run(quad: QuadSimulation, keys: string[], seconds: number) {
  const pressed = new Set(keys);
  for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) quad.step(pressed, PHYSICS_DT);
}

describe('flying with a game controller', () => {
  it('in angle mode the right stick banks the quad at once, and the left stick climbs', () => {
    const quad = new QuadSimulation();
    quad.setAnalog({ throttle: 1, roll: 0, pitch: 0, yaw: 0 });
    run(quad, [], 1.5);
    expect(quad.state.position.y).toBeGreaterThan(0.5);
    quad.setAnalog({ throttle: 0, roll: 1, pitch: 0, yaw: 0 });
    run(quad, [], 0.8);
    const right = bodyToWorld(quad.state.orientation, new Vector3(0, 0, 1));
    expect(right.y).toBeLessThan(-0.2); // right side down
    quad.setAnalog(undefined);
    run(quad, [], 3);
    expect(Math.acos(bodyToWorld(quad.state.orientation, new Vector3(0, 1, 0)).y) / DEG).toBeLessThan(3);
  });

  it('in acro a centered throttle stick hovers and a pitch stick turns at the rate of the profile', () => {
    const quad = new QuadSimulation();
    quad.startHovering(60);
    run(quad, [], 1);
    quad.handleKey('KeyM');
    quad.setAnalog({ throttle: 0, roll: 0, pitch: 0, yaw: 0 });
    run(quad, [], 2);
    expect(Math.abs(quad.state.position.y - 60)).toBeLessThan(0.8);
    quad.setAnalog({ throttle: 0, roll: 0, pitch: 0.5, yaw: 0 });
    run(quad, [], 0.4);
    // half stick = 0.5 * 200 + 0.125 * 500 = 162.5 °/s
    expect(quad.state.omega.z / DEG).toBeGreaterThan(140);
    expect(quad.state.omega.z / DEG).toBeLessThan(185);
  });

  it('with no controller it flies with the keys as before', () => {
    const quad = new QuadSimulation();
    quad.setAnalog({ throttle: 0, roll: 0, pitch: 0, yaw: 0 });
    quad.setAnalog(undefined);
    run(quad, ['KeyW'], 1.5);
    expect(quad.state.position.y).toBeGreaterThan(0.5);
  });
});

describe('modes, camera and crashes', () => {
  it('acro asks for the FPV camera, angle mode has no preference', () => {
    const quad = new QuadSimulation();
    expect(quad.preferredCamera).toBeUndefined();
    expect(quad.modeLabel).toBe('ANGLE');
    quad.handleKey('KeyM');
    expect(quad.preferredCamera).toBe('fpv');
    expect(quad.modeLabel).toBe('ACRO');
  });

  it('the rig changes to the camera that is asked for, and only when it is a change', () => {
    const rig = new CameraRig();
    expect(rig.mode).toBe('chase');
    rig.setMode('fpv');
    expect(rig.mode).toBe('fpv');
    rig.setMode('fpv');
    expect(rig.mode).toBe('fpv');
  });

  it('hitting the ground tells how hard, once; a gentle landing is below the crash speed', () => {
    const quad = new QuadSimulation();
    quad.state.position.y = 20;
    quad.handleKey('KeyM');
    quad.setAnalog({ throttle: -1, roll: 0, pitch: 0, yaw: 0 }); // motors off: it falls
    run(quad, [], 4);
    const hard = quad.takeImpact();
    expect(hard).toBeGreaterThan(CRASH_SPEED);
    expect(quad.takeImpact()).toBe(0);

    // (with the classic keys [S] is zero thrust: a free fall, 20 m/s and more without the old heavy air drag. The radio keys sink at a set speed.)
    QuadSimulation.radioControlsByDefault = true;
    const gentle = new QuadSimulation();
    QuadSimulation.radioControlsByDefault = false;
    run(gentle, ['KeyW'], 2);
    run(gentle, ['KeyS'], 6);
    expect(gentle.takeImpact()).toBeLessThan(CRASH_SPEED);
  });
});
