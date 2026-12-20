import { graphRange, valueToY } from '../telemetry/graphRange';
import type { FlightData } from '../telemetry/flightData';
import type { TelemetryRecorder, TelemetrySample } from '../telemetry/recorder';
import { radToDeg } from '../units';

const SKY = '#3b78c4';
const GROUND = '#7a5a36';
const TEXT = '#e8ecf4';
const PANEL = 'rgba(0, 0, 0, 0.55)';

const HORIZON_SIZE = 170; // px
const GRAPH_WIDTH = 300; // px
const GRAPH_HEIGHT = 70; // px
const GRAPH_SECONDS = 20; // how much time one graph shows
const PIXELS_PER_DEGREE = 3; // pitch scale of the artificial horizon

interface GraphSpec {
  label: string;
  unit: string;
  color: string;
  minSpan: number;
  values: (sample: TelemetrySample) => number;
  needsBattery?: boolean; // drawn only for vehicles that have a battery
}

const GRAPHS: readonly GraphSpec[] = [
  { label: 'Altitude', unit: 'm', color: '#6ee7b7', minSpan: 2, values: (s) => s.altitude },
  { label: 'Speed', unit: 'm/s', color: '#fbbf24', minSpan: 2, values: (s) => s.speed },
  { label: 'Roll', unit: '°', color: '#f87171', minSpan: 20, values: (s) => radToDeg(s.roll) },
  { label: 'Pitch', unit: '°', color: '#60a5fa', minSpan: 20, values: (s) => radToDeg(s.pitch) },
  { label: 'Battery', unit: 'V', color: '#a78bfa', minSpan: 2, values: (s) => s.voltage ?? 0, needsBattery: true },
  { label: 'Current', unit: 'A', color: '#fb923c', minSpan: 20, values: (s) => s.current ?? 0, needsBattery: true },
];

function makeCanvas(width: number, height: number, style: string): HTMLCanvasElement {
  const canvas = document.createElement('canvas');
  const scale = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  canvas.style.cssText = `position:fixed;width:${width}px;height:${height}px;pointer-events:none;${style}`;
  const context = canvas.getContext('2d');
  context?.scale(scale, scale);
  document.body.appendChild(canvas);
  return canvas;
}

// The on-screen instruments: an artificial horizon and graphs over time.
export class Hud {
  visible = true;
  private horizon = makeCanvas(HORIZON_SIZE, HORIZON_SIZE, 'bottom:16px;left:50%;margin-left:-85px;');
  private graphs = makeCanvas(
    GRAPH_WIDTH,
    GRAPHS.length * (GRAPH_HEIGHT + 8) + 8,
    'top:12px;right:12px;',
  );

  toggle() {
    this.setVisible(!this.visible);
  }

  setVisible(visible: boolean) {
    this.visible = visible;
    this.horizon.style.display = this.visible ? 'block' : 'none';
    this.graphs.style.display = this.visible ? 'block' : 'none';
  }

  draw(data: FlightData, recorder: TelemetryRecorder) {
    if (!this.visible) return;
    this.drawHorizon(data);
    this.drawGraphs(recorder);
  }

  private drawHorizon(data: FlightData) {
    const context = this.horizon.getContext('2d');
    if (!context) return;
    const size = HORIZON_SIZE;
    const radius = size / 2 - 4;
    context.clearRect(0, 0, size, size);

    context.save();
    context.translate(size / 2, size / 2);
    context.beginPath();
    context.arc(0, 0, radius, 0, Math.PI * 2);
    context.clip();

    // The world turns the opposite way of the quad. Positive roll = right side
    // down, so the horizon turns counter-clockwise on the screen.
    context.rotate(-data.roll);
    // Nose up = the horizon goes down on the screen
    const shift = radToDeg(data.pitch) * PIXELS_PER_DEGREE;
    context.translate(0, shift);
    context.fillStyle = SKY;
    context.fillRect(-size, -size * 2, size * 2, size * 2);
    context.fillStyle = GROUND;
    context.fillRect(-size, 0, size * 2, size * 2);

    // Horizon line and pitch ladder every 10 degrees
    context.strokeStyle = TEXT;
    context.fillStyle = TEXT;
    context.lineWidth = 2;
    context.font = '10px monospace';
    context.beginPath();
    context.moveTo(-size, 0);
    context.lineTo(size, 0);
    context.stroke();
    context.lineWidth = 1;
    for (let degrees = -30; degrees <= 30; degrees += 10) {
      if (degrees === 0) continue;
      const y = -degrees * PIXELS_PER_DEGREE;
      const half = degrees % 20 === 0 ? 22 : 12;
      context.beginPath();
      context.moveTo(-half, y);
      context.lineTo(half, y);
      context.stroke();
      context.fillText(String(Math.abs(degrees)), half + 4, y + 3);
    }
    context.restore();

    // Fixed symbol of the quad in the middle, and the frame
    context.save();
    context.translate(size / 2, size / 2);
    context.strokeStyle = '#ffd34d';
    context.lineWidth = 3;
    context.beginPath();
    context.moveTo(-36, 0);
    context.lineTo(-12, 0);
    context.lineTo(-12, 8);
    context.moveTo(36, 0);
    context.lineTo(12, 0);
    context.lineTo(12, 8);
    context.stroke();
    context.beginPath();
    context.arc(0, 0, 2, 0, Math.PI * 2);
    context.fillStyle = '#ffd34d';
    context.fill();
    context.strokeStyle = PANEL;
    context.lineWidth = 4;
    context.beginPath();
    context.arc(0, 0, radius + 2, 0, Math.PI * 2);
    context.stroke();
    context.restore();
  }

  private drawGraphs(recorder: TelemetryRecorder) {
    const context = this.graphs.getContext('2d');
    if (!context) return;
    const width = GRAPH_WIDTH;
    context.clearRect(0, 0, width, this.graphs.height);

    const samples = recorder.samples;
    const last = samples[samples.length - 1];
    const now = last ? last.time : 0;
    const visible = samples.filter((s) => s.time >= now - GRAPH_SECONDS);

    const shown = GRAPHS.filter((graph) => !graph.needsBattery || last?.voltage !== undefined);
    shown.forEach((graph, index) => {
      const top = 8 + index * (GRAPH_HEIGHT + 8);
      context.fillStyle = PANEL;
      context.fillRect(0, top, width, GRAPH_HEIGHT);

      const values = visible.map(graph.values);
      const range = graphRange(values, graph.minSpan);

      // zero line, if it is inside the graph
      if (range.min < 0 && range.max > 0) {
        const zeroY = valueToY(0, range, top, GRAPH_HEIGHT);
        context.strokeStyle = 'rgba(255,255,255,0.2)';
        context.lineWidth = 1;
        context.beginPath();
        context.moveTo(0, zeroY);
        context.lineTo(width, zeroY);
        context.stroke();
      }

      context.strokeStyle = graph.color;
      context.lineWidth = 1.5;
      context.beginPath();
      visible.forEach((sample, i) => {
        const x = ((sample.time - (now - GRAPH_SECONDS)) / GRAPH_SECONDS) * width;
        const y = valueToY(graph.values(sample), range, top + 4, GRAPH_HEIGHT - 8);
        if (i === 0) context.moveTo(x, y);
        else context.lineTo(x, y);
      });
      context.stroke();

      const current = values[values.length - 1] ?? 0;
      context.fillStyle = TEXT;
      context.font = '12px monospace';
      context.fillText(`${graph.label} ${current.toFixed(1)} ${graph.unit}`, 8, top + 14);
      context.fillStyle = 'rgba(232,236,244,0.5)';
      context.fillText(`${range.max.toFixed(0)}`, width - 34, top + 14);
      context.fillText(`${range.min.toFixed(0)}`, width - 34, top + GRAPH_HEIGHT - 6);
    });
  }
}
