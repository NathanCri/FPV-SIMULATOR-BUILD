import { describe, it, expect } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  NO_CONTROLS,
  createAirplaneState,
  createTrainerPlane,
  stepAirplane,
} from '../src/physics/airplane';
import type { AirplaneState, FlightControls } from '../src/physics/airplane';
import { PLANE_GROUND_CLEARANCE, applyPlaneGround } from '../src/physics/airplaneGround';
import type { FlightStatus } from '../src/physics/airplaneGround';
import { PHYSICS_DT } from '../src/physics/constants';
import { bodyToWorld } from '../src/physics/rotation';

const DEG = Math.PI / 180;
const plane = createTrainerPlane();

function stateAt(y: number, vy = 0, vx = 0): AirplaneState {
  const state = createAirplaneState();
  state.position.set(0, y, 0);
  state.velocity.set(vx, vy, 0);
  return state;
}

function pitchOf(state: AirplaneState): number {
  return Math.asin(bodyToWorld(state.orientation, new Vector3(1, 0, 0)).y);
}

describe('airplane ground contact', () => {
  it('does nothing while the airplane is in the air', () => {
    const state = stateAt(5, -2, 10);
    const result = applyPlaneGround(state, 'flying', PHYSICS_DT);
    expect(result.status).toBe('flying');
    expect(result.state).toBe(state);
  });

  it('a soft touch is a landing: it stays on the ground and keeps rolling', () => {
    const result = applyPlaneGround(stateAt(0.05, -1, 10), 'flying', PHYSICS_DT);
    expect(result.status).toBe('landed');
    expect(result.state.position.y).toBeCloseTo(PLANE_GROUND_CLEARANCE, 9);
    expect(result.state.velocity.y).toBe(0);
    expect(result.state.velocity.x).toBeGreaterThan(9.9);
  });

  it('rolling friction slows the airplane down on the ground', () => {
    let state = stateAt(PLANE_GROUND_CLEARANCE, 0, 10);
    let status: FlightStatus = 'landed';
    for (let i = 0; i < 5 * 500; i++) ({ state, status } = applyPlaneGround(state, status, PHYSICS_DT));
    expect(state.velocity.x).toBeLessThan(4);
    expect(state.velocity.x).toBeGreaterThan(0);
  });

  it('touching the ground too fast is a crash: everything stops', () => {
    const result = applyPlaneGround(stateAt(0.05, -6, 10), 'flying', PHYSICS_DT);
    expect(result.status).toBe('crashed');
    expect(result.state.velocity.length()).toBe(0);
  });

  it('touching the ground upside down or very tilted is a crash', () => {
    const state = stateAt(0.05, -1, 10);
    state.orientation = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), 60 * DEG);
    expect(applyPlaneGround(state, 'flying', PHYSICS_DT).status).toBe('crashed');
  });

  it('a crashed airplane stays crashed and does not move', () => {
    const state = stateAt(5, -2, 10); // even if it is "in the air" in the data
    const result = applyPlaneGround(state, 'crashed', PHYSICS_DT);
    expect(result.status).toBe('crashed');
    expect(result.state.velocity.length()).toBe(0);
  });

  it('on the wheels the wings stay level and the nose cannot go under the ground', () => {
    const state = stateAt(PLANE_GROUND_CLEARANCE, 0, 5);
    state.orientation = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), 20 * DEG);
    const flat = applyPlaneGround(state, 'landed', PHYSICS_DT).state;
    const right = bodyToWorld(flat.orientation, new Vector3(0, 0, 1));
    expect(right.y).toBeCloseTo(0, 9);

    const nosedown = stateAt(PLANE_GROUND_CLEARANCE, 0, 5);
    nosedown.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), -10 * DEG);
    expect(pitchOf(applyPlaneGround(nosedown, 'landed', PHYSICS_DT).state)).toBeCloseTo(0, 9);

    const noseup = stateAt(PLANE_GROUND_CLEARANCE, 0, 5);
    noseup.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), 8 * DEG);
    expect(pitchOf(applyPlaneGround(noseup, 'landed', PHYSICS_DT).state) / DEG).toBeCloseTo(8, 6);
  });

  it('a gliding plane lands softly by itself with the stick centered', () => {
    // Start low and slow, in the glide, flying straight to the ground.
    let state = stateAt(3, 0, 0);
    state.velocity.set(12, -1.5, 0);
    state.orientation = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), -4 * DEG);
    let status: FlightStatus = 'flying';
    for (let i = 0; i < 10 * 500 && status === 'flying'; i++) {
      state = stepAirplane(plane, state, PHYSICS_DT, NO_CONTROLS);
      ({ state, status } = applyPlaneGround(state, status, PHYSICS_DT));
    }
    expect(status).toBe('landed');
  });
});

describe('take off', () => {
  it('full throttle on the runway, pull back at 10 m/s, and it flies away', () => {
    let state = stateAt(PLANE_GROUND_CLEARANCE);
    let status: FlightStatus = 'landed';
    let airborneAt = -1;
    let run = 0;
    for (let i = 0; i < 20 * 500; i++) {
      const controls: FlightControls = {
        ...NO_CONTROLS,
        throttle: 1,
        elevator: state.velocity.length() > 10 ? 0.5 : 0,
      };
      state = stepAirplane(plane, state, PHYSICS_DT, controls);
      ({ state, status } = applyPlaneGround(state, status, PHYSICS_DT));
      if (airborneAt < 0 && status === 'flying') {
        airborneAt = i / 500;
        run = state.position.x;
      }
      if (status === 'crashed') break;
    }
    expect(status).toBe('flying');
    expect(airborneAt).toBeGreaterThan(0.5);
    expect(airborneAt).toBeLessThan(8);
    expect(state.position.y).toBeGreaterThan(5);
    // the run on the ground is short, like a model plane (5 to 40 m)
    expect(run).toBeGreaterThan(3);
    expect(run).toBeLessThan(40);
  });
});
