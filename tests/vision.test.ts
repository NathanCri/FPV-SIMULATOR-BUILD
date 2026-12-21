import { describe, expect, it } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import { NO_LOOK, fpvLook } from '../src/render/fpvEffects';
import { osdCameraText } from '../src/render/osd';
import { DAY_LIGHT, NIGHT_LIGHT, nextVision, sceneLight, visionCode, visionLabel } from '../src/render/vision';

const state = { omega: new Vector3(), velocity: new Vector3(), orientation: new Quaternion() };

describe('the vision modes', () => {
  it('[V] goes day -> night -> thermal -> day, and the codes are the ones of the shader', () => {
    expect(nextVision('day')).toBe('night');
    expect(nextVision('night')).toBe('thermal');
    expect(nextVision('thermal')).toBe('day');
    expect([visionCode('day'), visionCode('night'), visionCode('thermal')]).toEqual([0, 1, 2]);
    expect(visionLabel('thermal')).toBe('THERMAL');
  });

  it('the day look with the effects off is still "no look" (the picture is drawn without the shader)', () => {
    expect(fpvLook(state, 0.4, 105, 'off')).toBe(NO_LOOK);
    expect(fpvLook(state, 0.4, 105, 'off', 0, 0, 'day')).toBe(NO_LOOK);
  });

  it('night and thermal need the shader even when the effects are off, without bending the picture', () => {
    for (const mode of ['night', 'thermal'] as const) {
      const look = fpvLook(state, 0.4, 105, 'off', 0, 0, mode);
      expect(look).not.toBe(NO_LOOK);
      expect(look.vision).toBe(visionCode(mode));
      expect(look.distortion).toBe(0);
      expect(look.vignette).toBe(0);
    }
  });

  it('with the effects on the lens effects stay and the mode is in the look', () => {
    const look = fpvLook(state, 0.4, 105, 'normal', 0, 0, 'night');
    expect(look.vision).toBe(1);
    expect(look.distortion).toBeGreaterThan(0);
    expect(fpvLook(state, 0.4, 105, 'normal').vision).toBe(0);
  });

  it('only the night camera sees a dark world', () => {
    expect(sceneLight('day')).toBe(DAY_LIGHT);
    expect(sceneLight('thermal')).toBe(DAY_LIGHT);
    expect(sceneLight('night')).toBe(NIGHT_LIGHT);
    expect(NIGHT_LIGHT.sun).toBeLessThan(0.1 * DAY_LIGHT.sun);
  });

  it('the OSD line of the camera has the vision mode when it is given', () => {
    expect(osdCameraText(133, 25)).toBe('FOV:133°\nTILT:25°');
    expect(osdCameraText(133, -90, 'NIGHT')).toBe('FOV:133°\nTILT:-90°\nVIS:NIGHT');
  });
});
