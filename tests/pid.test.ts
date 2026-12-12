import { describe, it, expect } from 'vitest';
import { Pid } from '../src/control/pid';

describe('PID controller', () => {
  it('proportional term: output = kp * error', () => {
    const pid = new Pid({ kp: 2, ki: 0, kd: 0 });
    expect(pid.update(3, 0.01)).toBeCloseTo(6, 10);
  });

  it('integral term accumulates the error over time', () => {
    const pid = new Pid({ kp: 0, ki: 1, kd: 0 });
    expect(pid.update(2, 0.5)).toBeCloseTo(1, 10); // integral = 2 * 0.5
    expect(pid.update(2, 0.5)).toBeCloseTo(2, 10); // integral = 2
  });

  it('derivative term reacts to the change of the error', () => {
    const pid = new Pid({ kp: 0, ki: 0, kd: 1 });
    expect(pid.update(0, 0.1)).toBeCloseTo(0, 10); // first call: no derivative yet
    expect(pid.update(1, 0.1)).toBeCloseTo(10, 10); // (1 - 0) / 0.1
  });

  it('anti-windup: the integral term never exceeds its limit', () => {
    const pid = new Pid({ kp: 0, ki: 2, kd: 0 }, 1);
    let output = 0;
    for (let i = 0; i < 1000; i++) {
      output = pid.update(10, 0.01);
    }
    expect(output).toBeCloseTo(1, 10);
  });

  it('after the error changes sign, a limited integral recovers quickly', () => {
    const pid = new Pid({ kp: 0, ki: 2, kd: 0 }, 1);
    for (let i = 0; i < 1000; i++) pid.update(10, 0.01); // long saturation
    let output = 1;
    for (let i = 0; i < 10; i++) output = pid.update(-10, 0.01);
    expect(output).toBeLessThan(0.9); // already coming down
  });

  it('reset clears the memory of the controller', () => {
    const pid = new Pid({ kp: 1, ki: 1, kd: 1 });
    pid.update(5, 0.1);
    pid.update(7, 0.1);
    pid.reset();
    expect(pid.update(0, 0.1)).toBeCloseTo(0, 10);
  });
});