import { Vector3 } from 'three';
import { DroneFileError, droneToJson, parseDroneText } from '../drones/schema';
import type { Drone } from '../drones/schema';
import { loadStandardDrone } from '../drones/library';
import { analysisLines } from './analysis';
import { addPart, detectTailType, removePart, renamePart, resizeSurface, setIncidence, setPartMass, setPartPosition, setQuadArmLength, setStaticThrust, setTailType } from './edit';
import type { TailType } from './edit';
import { EditorState } from './editorState';
import {
  TAIL_TYPE_NOTES, cmToMeters, formatNumber, massFromDisplay, massToDisplay, metersToCm, otherUnit, quadArmLength, surfaceGroups,
} from './fields';
import type { MassUnit } from './fields';

// The screen of the drone editor: a panel on the right side. It only draws and
// reads the fields; every change goes through EditorState and the functions of
// edit.ts, which check it. Press [B] to open or close it.

export interface EditorCallbacks {
  onFly(drone: Drone): void; // "Fly this design"
  onClose(): void;
}

const COLORS = { text: '#e8ecf4', dim: '#8c97ad', error: '#ff7b72', warning: '#e3b341', ok: '#56d364', accent: '#4c8dff' };

const STYLE = `
.drone-editor { position: fixed; top: 0; right: 0; bottom: 0; width: 560px; overflow-y: auto; box-sizing: border-box;
  padding: 12px 14px; background: #0c101a; color: ${COLORS.text}; font: 12px monospace; z-index: 100;
  border-left: 1px solid #2c3548; }
.drone-editor h2 { margin: 0 0 8px; font-size: 14px; }
.drone-editor h3 { margin: 14px 0 6px; font-size: 12px; color: ${COLORS.accent}; text-transform: uppercase; letter-spacing: 0.05em; }
.drone-editor input, .drone-editor select { background: #1b2234; color: ${COLORS.text}; border: 1px solid #38425a;
  border-radius: 3px; font: 12px monospace; padding: 2px 4px; box-sizing: border-box; }
.drone-editor input[type=number] { width: 100%; }
.drone-editor .field input[type=number] { width: 70px; }
.drone-editor input.wide { width: 100%; }
.drone-editor button { background: #26304a; color: ${COLORS.text}; border: 1px solid #38425a; border-radius: 3px;
  font: 12px monospace; padding: 4px 8px; cursor: pointer; margin: 0 4px 4px 0; }
.drone-editor button:hover:not(:disabled) { background: #34416a; }
.drone-editor button:disabled { opacity: 0.4; cursor: default; }
.drone-editor button.fly { background: #1f6f43; border-color: #2ea043; font-weight: bold; }
.drone-editor .row { display: grid; grid-template-columns: 1fr 62px 56px 58px 58px 58px 24px; gap: 4px; align-items: center; margin-bottom: 3px; }
.drone-editor .row.head { color: ${COLORS.dim}; }
.drone-editor .field { display: flex; justify-content: space-between; align-items: center; margin-bottom: 3px; }
.drone-editor .alt { color: ${COLORS.dim}; font-size: 11px; }
`;

function element<K extends keyof HTMLElementTagNameMap>(tag: K, text = '', css = ''): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  if (text) node.textContent = text;
  if (css) node.style.cssText = css;
  return node;
}

export class EditorPanel {
  readonly element: HTMLDivElement;
  private state: EditorState;
  private unit: MassUnit = 'kg';
  private refreshers: (() => void)[] = [];
  private readonly callbacks: EditorCallbacks;
  // pieces of the screen that change without rebuilding everything
  private messageBox = element('div');
  private analysisBox = element('div');
  private undoButton = element('button', 'Undo');

  constructor(start: Drone, callbacks: EditorCallbacks) {
    this.callbacks = callbacks;
    this.state = new EditorState(start);
    const style = document.createElement('style');
    style.textContent = STYLE;
    document.head.appendChild(style);
    this.element = element('div');
    this.element.className = 'drone-editor';
    this.element.style.display = 'none';
    // The keys typed in the panel must not fly the drone
    this.element.addEventListener('keydown', (event) => {
      if (event.code === 'Escape') this.close();
      else event.stopPropagation();
    });
    this.element.addEventListener('keyup', (event) => event.stopPropagation());
    document.body.appendChild(this.element);
  }

  get isOpen(): boolean {
    return this.element.style.display !== 'none';
  }

  // Opens the editor with a copy of this drone (usually the one that is flying).
  open(drone: Drone): void {
    this.state = new EditorState(drone);
    this.element.style.display = 'block';
    this.build();
  }

  close(): void {
    if (!this.isOpen) return;
    this.element.style.display = 'none';
    this.callbacks.onClose();
  }

  // ----------------------------------------------------------------- building

  private build(): void {
    this.refreshers = [];
    this.element.replaceChildren();
    const drone = this.state.drone;

    this.element.append(element('h2', `Drone editor: ${drone.name}`));
    this.element.append(this.buildToolbar());
    this.messageBox = element('div', '', `min-height:16px;margin:4px 0;color:${COLORS.error};white-space:pre-wrap;`);
    this.element.append(this.messageBox);

    this.element.append(element('h3', 'Parts'));
    this.element.append(this.buildParts());

    if (drone.type === 'airplane') {
      this.element.append(element('h3', 'Airplane'));
      this.buildAirplaneFields();
    } else {
      this.element.append(element('h3', 'Quad'));
      this.buildQuadFields();
    }

    this.element.append(element('h3', 'Live numbers'));
    this.analysisBox = element('div', '', 'white-space:pre-wrap;');
    this.element.append(this.analysisBox);
    this.refresh();
  }

  private button(label: string, onClick: () => void, className = ''): HTMLButtonElement {
    const button = element('button', label);
    if (className) button.className = className;
    button.addEventListener('click', onClick);
    return button;
  }

  private buildToolbar(): HTMLElement {
    const bar = element('div');
    bar.append(this.button('Fly this design', () => this.callbacks.onFly(this.state.drone), 'fly'));
    this.undoButton = this.button('Undo', () => {
      if (this.state.undo()) this.build();
    });
    bar.append(this.undoButton);
    bar.append(
      this.button('Standard drone', () => {
        this.state.load(loadStandardDrone(this.state.drone.type));
        this.build();
      }),
    );
    bar.append(this.button('Save JSON', () => this.save()));
    bar.append(this.button('Open JSON', () => this.openFile()));
    bar.append(this.button('Close [B]', () => this.close()));

    const unitLabel = element('span', ' mass in ', `color:${COLORS.dim};`);
    const select = element('select');
    for (const unit of ['kg', 'lb'] as const) select.append(new Option(unit, unit, false, unit === this.unit));
    select.addEventListener('change', () => {
      this.unit = select.value as MassUnit;
      this.build();
    });
    unitLabel.append(select);
    bar.append(unitLabel);
    return bar;
  }

  private buildParts(): HTMLElement {
    const box = element('div');
    const head = element('div');
    head.className = 'row head';
    for (const text of ['part', `mass ${this.unit}`, `= ${otherUnit(this.unit)}`, 'x cm', 'y cm', 'z cm', '']) head.append(element('span', text));
    box.append(head);

    this.state.drone.parts.forEach((part, index) => {
      const row = element('div');
      row.className = 'row';

      const name = element('input');
      name.className = 'wide';
      name.title = part.tag ? `tag: ${part.tag}` : 'no tag';
      name.addEventListener('change', () => this.edit(() => this.state.apply((d) => renamePart(d, index, name.value))));
      this.refreshers.push(() => (name.value = this.state.drone.parts[index]?.name ?? ''));
      row.append(name);

      const mass = this.numberInput(this.unit === 'kg' ? 0.005 : 0.01);
      mass.addEventListener('change', () =>
        this.numberEdit(mass, (value) => this.state.apply((d) => setPartMass(d, index, massFromDisplay(value, this.unit)))),
      );
      this.refreshers.push(() => {
        mass.value = formatNumber(massToDisplay(this.state.drone.parts[index]?.mass ?? 0, this.unit), 4);
      });
      row.append(mass);

      // the same mass in the other unit, so kg and lb are always both on the screen
      const alt = element('span');
      alt.className = 'alt';
      this.refreshers.push(() => {
        const kg = this.state.drone.parts[index]?.mass ?? 0;
        alt.textContent = formatNumber(massToDisplay(kg, otherUnit(this.unit)), 3);
      });
      row.append(alt);

      (['x', 'y', 'z'] as const).forEach((axis) => {
        const input = this.numberInput(0.5);
        input.addEventListener('change', () =>
          this.numberEdit(input, (cm) => {
            const current = this.state.drone.parts[index]?.position ?? new Vector3();
            const next = current.clone();
            next[axis] = cmToMeters(cm);
            return this.state.apply((d) => setPartPosition(d, index, next));
          }),
        );
        this.refreshers.push(() => {
          input.value = formatNumber(metersToCm(this.state.drone.parts[index]?.position[axis] ?? 0), 2);
        });
        row.append(input);
      });

      const remove = this.button('×', () => {
        if (this.state.apply((d) => removePart(d, index))) this.build();
        else this.refresh();
      });
      remove.title = 'remove this part';
      row.append(remove);
      box.append(row);

    });

    box.append(
      this.button('+ Add part', () => {
        const part = { name: 'new part', mass: 0.05, position: new Vector3(), size: new Vector3(0.03, 0.03, 0.03) };
        if (this.state.apply((d) => addPart(d, part))) this.build();
        else this.refresh();
      }),
    );
    return box;
  }

  private buildAirplaneFields(): void {
    const drone = this.state.drone;
    if (drone.type !== 'airplane') return;

    // The kind of tail: conventional, T-tail or canard
    const tailRow = element('div');
    tailRow.className = 'field';
    tailRow.append(element('span', 'tail type'));
    const tailSelect = element('select');
    for (const type of ['conventional', 't-tail', 'canard', 'custom']) tailSelect.append(new Option(type, type));
    tailSelect.options[3]!.disabled = true; // 'custom' is only shown, it cannot be chosen
    tailSelect.addEventListener('change', () =>
      this.edit(() => this.state.applyAirplane((d) => setTailType(d, tailSelect.value as TailType))),
    );
    tailRow.append(tailSelect);
    this.element.append(tailRow);
    const tailNote = element('div', '', `color:${COLORS.dim};margin:0 0 4px;`);
    this.element.append(tailNote);
    this.refreshers.push(() => {
      const current = this.state.drone;
      const type = current.type === 'airplane' ? detectTailType(current) : 'custom';
      tailSelect.value = type;
      tailNote.textContent = TAIL_TYPE_NOTES[type] ?? '';
    });

    for (const group of surfaceGroups(drone)) {
      this.element.append(element('div', group.label, `margin:8px 0 3px;color:${COLORS.dim};`));
      const read = () => {
        const current = this.state.drone;
        return current.type === 'airplane' ? surfaceGroups(current).find((g) => g.tag === group.tag) : undefined;
      };
      this.field('span (cm)', 1, () => metersToCm(read()?.spanM ?? 0), (cm) =>
        this.state.applyAirplane((d) => resizeSurface(d, group.tag, { spanM: cmToMeters(cm) })),
      );
      this.field('chord (cm)', 0.5, () => metersToCm(read()?.chordM ?? 0), (cm) =>
        this.state.applyAirplane((d) => resizeSurface(d, group.tag, { chordM: cmToMeters(cm) })),
      );
      if (group.hasIncidence) {
        this.field('incidence (deg)', 0.5, () => read()?.incidenceDeg ?? 0, (deg) =>
          this.state.applyAirplane((d) => setIncidence(d, group.tag, deg)),
        );
      }
    }
    this.element.append(element('div', 'Motor', `margin:8px 0 3px;color:${COLORS.dim};`));
    this.field('static thrust (N)', 0.5, () => {
      const current = this.state.drone;
      return current.type === 'airplane' ? current.propulsion.staticThrust : 0;
    }, (newtons) => this.state.applyAirplane((d) => setStaticThrust(d, newtons)));
    this.element.append(
      element('div', 'Move the wing, tail or motor with the x/y of their parts above: what is fixed to a part moves with it.', `color:${COLORS.dim};margin-top:6px;`),
    );
  }

  private buildQuadFields(): void {
    this.field('arm length (cm)', 0.5, () => {
      const current = this.state.drone;
      return current.type === 'quad' ? metersToCm(quadArmLength(current)) : 0;
    }, (cm) => this.state.applyQuad((d) => setQuadArmLength(d, cmToMeters(cm))));
  }

  // One labeled number field of the airplane/quad sections.
  private field(label: string, step: number, get: () => number, set: (value: number) => boolean): void {
    const row = element('div');
    row.className = 'field';
    row.append(element('span', label));
    const input = this.numberInput(step);
    input.addEventListener('change', () => this.numberEdit(input, set));
    this.refreshers.push(() => (input.value = formatNumber(get(), 2)));
    row.append(input);
    this.element.append(row);
  }

  private numberInput(step: number): HTMLInputElement {
    const input = element('input');
    input.type = 'number';
    input.step = String(step);
    return input;
  }

  // ------------------------------------------------------------------ editing

  private numberEdit(input: HTMLInputElement, set: (value: number) => boolean): void {
    const value = Number(input.value);
    if (input.value.trim() === '' || !Number.isFinite(value)) {
      this.state.fail('That is not a number');
      this.refresh();
      return;
    }
    this.edit(() => set(value));
  }

  // Runs an edit and shows the result. If it was not allowed, the message is shown
  // and the fields go back to the numbers of the drone.
  private edit(run: () => boolean): void {
    run();
    this.refresh();
  }

  // Puts the numbers of the drone in all the fields and redraws the analysis.
  private refresh(): void {
    for (const refresher of this.refreshers) refresher();
    this.messageBox.textContent = this.state.message;
    this.undoButton.disabled = !this.state.canUndo;
    this.analysisBox.replaceChildren();
    for (const line of analysisLines(this.state.analysis)) {
      const color = line.startsWith('ERROR') ? COLORS.error : line.startsWith('WARNING') ? COLORS.warning : line.startsWith('No problems') ? COLORS.ok : COLORS.text;
      this.analysisBox.append(element('div', line, `color:${color};`));
    }
  }

  // -------------------------------------------------------------------- files

  private save(): void {
    const drone = this.state.drone;
    const blob = new Blob([droneToJson(drone)], { type: 'application/json' });
    const link = document.createElement('a');
    link.href = URL.createObjectURL(blob);
    link.download = `${drone.name.replace(/[^a-z0-9]+/gi, '-').replace(/^-|-$/g, '').toLowerCase() || 'drone'}.json`;
    link.click();
    URL.revokeObjectURL(link.href);
  }

  private openFile(): void {
    const input = element('input');
    input.type = 'file';
    input.accept = '.json,application/json';
    input.addEventListener('change', async () => {
      const file = input.files?.[0];
      if (!file) return;
      try {
        this.state.load(parseDroneText(await file.text()));
        this.build();
      } catch (error) {
        if (!(error instanceof DroneFileError)) throw error;
        this.state.fail(`${file.name} is not a valid drone:\n- ${error.problems.join('\n- ')}`);
        this.refresh();
      }
    });
    input.click();
  }
}
