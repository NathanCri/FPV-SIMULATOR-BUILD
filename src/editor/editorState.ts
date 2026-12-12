import type { AirplaneDrone, Drone, QuadDrone } from '../drones/schema';
import { analyzeDrone } from './analysis';
import type { DroneAnalysis } from './analysis';
import { EditError, cloneDrone } from './edit';

const MAX_HISTORY = 100;

// What the editor remembers: the drone being edited, the history for "undo" and
// the last message. It has no screen in it, so it can be tested.
export class EditorState {
  drone: Drone;
  message = ''; // the last problem, empty when the last edit worked
  private history: Drone[] = [];
  private cachedAnalysis: DroneAnalysis | undefined;

  constructor(start: Drone) {
    this.drone = cloneDrone(start);
  }

  get canUndo(): boolean {
    return this.history.length > 0;
  }

  // The live numbers of the current drone (computed once per change).
  get analysis(): DroneAnalysis {
    this.cachedAnalysis ??= analyzeDrone(this.drone);
    return this.cachedAnalysis;
  }

  private commit(next: Drone): void {
    this.history.push(this.drone);
    if (this.history.length > MAX_HISTORY) this.history.shift();
    this.drone = next;
    this.cachedAnalysis = undefined;
    this.message = '';
  }

  // Runs an edit. Returns false (and keeps the drone) if the edit is not allowed.
  apply(operation: (drone: Drone) => Drone): boolean {
    try {
      this.commit(operation(this.drone));
      return true;
    } catch (error) {
      if (error instanceof EditError) {
        this.message = error.message;
        return false;
      }
      throw error;
    }
  }

  applyAirplane(operation: (drone: AirplaneDrone) => AirplaneDrone): boolean {
    return this.apply((drone) => {
      if (drone.type !== 'airplane') throw new EditError('This edit is only for airplanes');
      return operation(drone);
    });
  }

  applyQuad(operation: (drone: QuadDrone) => QuadDrone): boolean {
    return this.apply((drone) => {
      if (drone.type !== 'quad') throw new EditError('This edit is only for quads');
      return operation(drone);
    });
  }

  // Replaces the whole drone (a file that was opened, or the standard one).
  // It can be undone too.
  load(drone: Drone): void {
    this.commit(cloneDrone(drone));
  }

  undo(): boolean {
    const previous = this.history.pop();
    if (!previous) return false;
    this.drone = previous;
    this.cachedAnalysis = undefined;
    this.message = '';
    return true;
  }

  // Something the editor wants to say that is not an edit (a file that is not valid).
  fail(message: string): void {
    this.message = message;
  }
}
