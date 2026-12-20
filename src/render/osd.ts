import { msToKmh } from '../units';

// The "on screen display" of an FPV goggle: a small cross in the middle and a line of numbers at the bottom.
export interface OsdData {
  speed: number; // m/s
  altitude: number; // m
  throttle: number; // 0..1, the lever (acro) or the motors (angle)
  mode: string; // 'ACRO' / 'ANGLE'
  aim: number; // degrees, where the camera looks compared to the horizon (+ = above)
}

export function osdText(data: OsdData): string {
  const speed = Math.round(msToKmh(data.speed)).toString().padStart(3, ' ');
  const altitude = Math.max(data.altitude, 0).toFixed(1).padStart(5, ' ');
  const throttle = Math.round(100 * data.throttle).toString().padStart(3, ' ');
  const aim = `${data.aim >= 0 ? '+' : '-'}${Math.abs(Math.round(data.aim)).toString().padStart(2, '0')}°`;
  return `${data.mode}   SPD ${speed} km/h   ALT ${altitude} m   THR ${throttle}%   CAM ${aim}`;
}

// Two small DOM elements over the picture
export class Osd {
  private readonly cross = document.createElement('div');
  private readonly line = document.createElement('div');

  constructor() {
    this.cross.style.cssText =
      'position:fixed;left:50%;top:50%;width:26px;height:26px;margin:-13px 0 0 -13px;' +
      'pointer-events:none;display:none;opacity:0.85;' +
      'background:' +
      'linear-gradient(#fff,#fff) 0 50%/8px 2px no-repeat,' +
      'linear-gradient(#fff,#fff) 100% 50%/8px 2px no-repeat,' +
      'linear-gradient(#fff,#fff) 50% 0/2px 8px no-repeat,' +
      'linear-gradient(#fff,#fff) 50% 100%/2px 8px no-repeat;';
    this.line.style.cssText =
      'position:fixed;left:0;right:0;bottom:22px;text-align:center;pointer-events:none;display:none;' +
      'color:#fff;font:15px monospace;white-space:pre;letter-spacing:1px;text-shadow:0 0 3px #000;';
    document.body.appendChild(this.cross);
    document.body.appendChild(this.line);
  }

  show(visible: boolean, data?: OsdData) {
    const display = visible ? 'block' : 'none';
    this.cross.style.display = display;
    this.line.style.display = display;
    if (visible && data) this.line.textContent = osdText(data);
  }
}
