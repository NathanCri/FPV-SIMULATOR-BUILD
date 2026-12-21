import { msToKmh } from '../units';
import type { BatteryReading } from '../physics/battery';
import { formatTime } from '../telemetry/flightStats';
import type { StickDisplay } from '../simulations/types';

const STICK_BOX = 58; // px, one stick box
const STICK_DOT = 9; // px

// The "on screen display" of an FPV goggle: a small cross in the middle and a line of numbers at the bottom.
export interface OsdData {
  speed: number; // m/s
  altitude: number; // m
  throttle: number; // 0..1, the lever (acro) or the motors (angle)
  mode: string; // 'ACRO' / 'ANGLE'
  aim: number; // degrees, where the camera looks compared to the horizon (+ = above)
  battery?: BatteryReading; // second line of the OSD, if the vehicle has a battery
  airTime?: number; // s in the air
  blink?: boolean; // the warning is on or off in this moment
  fov?: number; // degrees, horizontal field of view of the FPV camera (shown at the left)
  tilt?: number; // degrees, tilt of the FPV camera on the frame
  vision?: string; // 'DAY' / 'NIGHT' / 'THERMAL'
  sticks?: StickDisplay; // where the sticks are (two boxes with a dot, at the bottom)
}

// The camera lines at the left of the picture, like the goggles of the videos: FOV:130° / TILT:45°
export function osdCameraText(fov: number, tilt: number, vision?: string): string {
  return `FOV:${Math.round(fov)}°\nTILT:${Math.round(tilt)}°${vision ? `\nVIS:${vision}` : ''}`;
}

// The battery line of an FPV goggle: voltage, current, used charge and time in the air.
// When the battery is low the line has a warning that blinks.
export function osdBatteryText(battery: BatteryReading, airTime = 0, blink = true): string {
  const text =
    `${battery.voltage.toFixed(1).padStart(4, ' ')}V ${battery.cellVoltage.toFixed(2)}V/c   ` +
    `${battery.current.toFixed(0).padStart(3, ' ')}A   ${Math.round(battery.drawnMah).toString().padStart(4, ' ')}mAh   ` +
    `${formatTime(airTime)}`;
  if (!battery.low) return text;
  const warning = battery.critical ? 'BATTERY EMPTY' : 'LOW BATTERY';
  return `${text}   ${blink ? warning : ' '.repeat(warning.length)}`;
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
  private readonly batteryLine = document.createElement('div');
  private readonly cameraInfo = document.createElement('div');
  private readonly sticks = document.createElement('div');
  private readonly dots: HTMLDivElement[] = [];

  constructor() {
    this.cross.style.cssText =
      'position:fixed;left:50%;top:50%;width:26px;height:26px;margin:-13px 0 0 -13px;' +
      'pointer-events:none;display:none;opacity:0.85;' +
      'background:' +
      'linear-gradient(#fff,#fff) 0 50%/8px 2px no-repeat,' +
      'linear-gradient(#fff,#fff) 100% 50%/8px 2px no-repeat,' +
      'linear-gradient(#fff,#fff) 50% 0/2px 8px no-repeat,' +
      'linear-gradient(#fff,#fff) 50% 100%/2px 8px no-repeat;';
    const textStyle = (bottom: number) =>
      `position:fixed;left:0;right:0;bottom:${bottom}px;text-align:center;pointer-events:none;display:none;` +
      'color:#fff;font:15px monospace;white-space:pre;letter-spacing:1px;text-shadow:0 0 3px #000;';
    this.line.style.cssText = textStyle(22);
    this.batteryLine.style.cssText = textStyle(46);
    this.cameraInfo.style.cssText =
      'position:fixed;left:7%;top:62%;pointer-events:none;display:none;color:#fff;font:15px monospace;' +
      'white-space:pre;letter-spacing:1px;text-shadow:0 0 3px #000;';
    // two stick boxes (left: throttle and yaw, right: pitch and roll), each with a dot
    this.sticks.style.cssText =
      'position:fixed;left:50%;bottom:52px;transform:translateX(-50%);display:none;gap:46px;pointer-events:none;';
    for (let i = 0; i < 2; i++) {
      const box = document.createElement('div');
      box.style.cssText =
        `position:relative;width:${STICK_BOX}px;height:${STICK_BOX}px;border:2px solid rgba(255,255,255,0.85);` +
        'box-sizing:border-box;' +
        'background:linear-gradient(rgba(255,255,255,0.5),rgba(255,255,255,0.5)) 50% 0/1px 100% no-repeat,' +
        'linear-gradient(rgba(255,255,255,0.5),rgba(255,255,255,0.5)) 0 50%/100% 1px no-repeat;';
      const dot = document.createElement('div');
      dot.style.cssText = `position:absolute;width:${STICK_DOT}px;height:${STICK_DOT}px;border-radius:50%;background:#fff;` +
        'box-shadow:0 0 3px #000;';
      box.appendChild(dot);
      this.dots.push(dot);
      this.sticks.appendChild(box);
    }
    document.body.appendChild(this.cameraInfo);
    document.body.appendChild(this.sticks);
    document.body.appendChild(this.batteryLine);
    document.body.appendChild(this.cross);
    document.body.appendChild(this.line);
  }

  show(visible: boolean, data?: OsdData) {
    const display = visible ? 'block' : 'none';
    this.cross.style.display = display;
    this.line.style.display = display;
    this.batteryLine.style.display = visible && data?.battery ? 'block' : 'none';
    this.cameraInfo.style.display = visible && data?.fov !== undefined ? 'block' : 'none';
    // The sticks are in both views: at the bottom of the FPV picture, and at the two sides of the horizon in the chase view
    this.sticks.style.display = data?.sticks ? 'flex' : 'none';
    this.sticks.style.bottom = visible ? '52px' : '72px';
    this.sticks.style.gap = visible ? '46px' : '200px';
    if (visible && data?.fov !== undefined) this.cameraInfo.textContent = osdCameraText(data.fov, data.tilt ?? 0, data.vision);
    if (data?.sticks) {
      const s = data.sticks;
      const place = (dot: HTMLDivElement | undefined, x: number, y: number) => {
        if (!dot) return;
        const room = (STICK_BOX - 4 - STICK_DOT) / 2; // inside the border
        dot.style.left = `${(STICK_BOX - 4) / 2 - STICK_DOT / 2 + x * room}px`;
        dot.style.top = `${(STICK_BOX - 4) / 2 - STICK_DOT / 2 - y * room}px`;
      };
      place(this.dots[0], s.leftX, s.leftY);
      place(this.dots[1], s.rightX, s.rightY);
    }
    if (visible && data) this.line.textContent = osdText(data);
    if (visible && data?.battery) {
      this.batteryLine.textContent = osdBatteryText(data.battery, data.airTime, data.blink);
      this.batteryLine.style.color = data.battery.critical ? '#ff4040' : data.battery.low ? '#ffd34d' : '#fff';
    }
  }
}
