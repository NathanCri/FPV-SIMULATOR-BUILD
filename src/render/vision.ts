// The vision modes of the FPV camera: [7] day, [8] night (a low light camera, green and grainy) and [9] thermal
// (a heat camera). They only change the picture: the physics is never touched.
export type VisionMode = 'day' | 'night' | 'thermal';
export const VISION_MODES: readonly VisionMode[] = ['day', 'night', 'thermal'];

export function nextVision(mode: VisionMode): VisionMode {
  return VISION_MODES[(VISION_MODES.indexOf(mode) + 1) % VISION_MODES.length] as VisionMode;
}

// The number the shader uses: 0 day, 1 night, 2 thermal
export function visionCode(mode: VisionMode): number {
  return VISION_MODES.indexOf(mode);
}

export function visionLabel(mode: VisionMode): string {
  return mode.toUpperCase();
}

// The light of the scene for each mode. The night camera sees a really dark world (it brings the light up
// in the picture); day and thermal see the daylight scene (the heat does not need light).
export interface SceneLight {
  sky: number; // multiplier of the color of the sky and the fog
  hemisphere: number; // intensity of the hemisphere light
  sun: number; // intensity of the sun
  ambient: number; // intensity of the soft light of the city
}
export const DAY_LIGHT: SceneLight = { sky: 1, hemisphere: 1.6, sun: 1.2, ambient: 0.75 };
export const NIGHT_LIGHT: SceneLight = { sky: 0.01, hemisphere: 0.15, sun: 0.06, ambient: 0.08 };

export function sceneLight(mode: VisionMode): SceneLight {
  return mode === 'night' ? NIGHT_LIGHT : DAY_LIGHT;
}
