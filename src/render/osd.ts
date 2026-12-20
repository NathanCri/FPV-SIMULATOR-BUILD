import { msToKmh } from '../units';
import type { BatteryReading } from '../physics/battery';
import { formatTime } from '../telemetry/flightStats';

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
    document.body.appendChild(this.batteryLine);
    document.body.appendChild(this.cross);
    document.body.appendChild(this.line);
  }

  show(visible: boolean, data?: OsdData) {
    const display = visible ? 'block' : 'none';
    this.cross.style.display = display;
    this.line.style.display = display;
    this.batteryLine.style.display = visible && data?.battery ? 'block' : 'none';
    if (visible && data) this.line.textContent = osdText(data);
    if (visible && data?.battery) {
      this.batteryLine.textContent = osdBatteryText(data.battery, data.airTime, data.blink);
      this.batteryLine.style.color = data.battery.critical ? '#ff4040' : data.battery.low ? '#ffd34d' : '#fff';
    }
  }
}
