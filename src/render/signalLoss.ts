// When a real FPV drone crashes, the video from the camera is lost: the picture breaks into
// digital noise ("CAM DISCONNECTED"), then comes back from black ("CAM CONNECTED").
// This only keeps the clock of that sequence: the drawing is done elsewhere.
export type SignalPhase = 'ok' | 'lost' | 'reconnecting';

// Hitting the ground faster than this (m/s) breaks the video. 6 m/s = 22 km/h (landing with [S] held is about 4).
export const CRASH_SPEED = 6;
export const LOST_TIME = 1.4; // s of noise
export const RECONNECT_TIME = 0.9; // s from black back to the picture
const COOLDOWN = 3; // s after a loss during which a new crash is ignored

export class SignalLoss {
  private elapsed = Infinity; // s since the crash
  private reconnect = false; // the picture has just come back (once)

  get phase(): SignalPhase {
    if (this.elapsed < LOST_TIME) return 'lost';
    if (this.elapsed < LOST_TIME + RECONNECT_TIME) return 'reconnecting';
    return 'ok';
  }

  // 0..1, how broken the picture is (1 = only noise)
  get glitch(): number {
    if (this.phase !== 'lost') return 0;
    return Math.min(1, 0.35 + this.elapsed / 0.25);
  }

  // 0..1, how black the picture is (1 = black, fades out while reconnecting)
  get black(): number {
    if (this.phase === 'lost') return 0;
    if (this.phase === 'ok') return 0;
    return 1 - (this.elapsed - LOST_TIME) / RECONNECT_TIME;
  }

  get text(): string {
    if (this.phase === 'lost') return 'CAM DISCONNECTED';
    if (this.phase === 'reconnecting') return 'CAM CONNECTED';
    return '';
  }

  // A new crash. Returns false if the signal is already lost or has just come back.
  trigger(): boolean {
    if (this.elapsed < LOST_TIME + RECONNECT_TIME + COOLDOWN) return false;
    this.elapsed = 0;
    return true;
  }

  update(dt: number) {
    if (this.elapsed === Infinity) return;
    const before = this.elapsed;
    this.elapsed += dt;
    if (before < LOST_TIME && this.elapsed >= LOST_TIME) this.reconnect = true;
  }

  // True once, at the moment the picture comes back (black): a new drone is put at the start
  // there, like in the real thing, so the jump is hidden by the black screen.
  takeReconnect(): boolean {
    const now = this.reconnect;
    this.reconnect = false;
    return now;
  }

  reset() {
    this.elapsed = Infinity;
    this.reconnect = false;
  }
}
