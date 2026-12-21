import { afterEach, describe, expect, it } from 'vitest';
import { PHYSICS_DT } from '../src/physics/constants';
import { QuadSimulation } from '../src/simulations/quadSimulation';

afterEach(() => {
  QuadSimulation.acroByDefault = false;
  QuadSimulation.radioControlsByDefault = false;
  QuadSimulation.armingRequired = false;
});

describe('acro as the default flight mode', () => {
  it('a new drone starts in angle mode unless acro is asked for', () => {
    expect(new QuadSimulation().modeLabel).toContain('ANGLE');
  });

  it('with acroByDefault the drone starts in acro, with the radio keys and disarmed', () => {
    QuadSimulation.radioControlsByDefault = true;
    QuadSimulation.armingRequired = true;
    QuadSimulation.acroByDefault = true;
    const sim = new QuadSimulation();
    expect(sim.modeLabel).toContain('ACRO');
    expect(sim.modeLabel).toContain('DISARMED');
    // disarmed: [W] does nothing, [Space] arms, then [W] lifts off
    const hold = (keys: string[], seconds: number) => {
      const pressed = new Set(keys);
      for (let i = 0; i < Math.round(seconds / PHYSICS_DT); i++) sim.step(pressed, PHYSICS_DT);
    };
    hold(['KeyW'], 1);
    expect(sim.state.position.y).toBeLessThan(0.2);
    sim.handleKey('Space');
    hold(['KeyW'], 2);
    expect(sim.state.position.y).toBeGreaterThan(1);
  });

  it('a reset keeps acro, and [2] still switches to angle', () => {
    QuadSimulation.radioControlsByDefault = true;
    QuadSimulation.acroByDefault = true;
    const sim = new QuadSimulation();
    sim.reset();
    expect(sim.modeLabel).toContain('ACRO');
    sim.handleKey('Digit2');
    expect(sim.modeLabel).toContain('ANGLE');
  });
});
