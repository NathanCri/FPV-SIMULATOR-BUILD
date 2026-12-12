import type { Drone } from '../drones/schema';
import { AirplaneSimulation } from './airplaneSimulation';
import { QuadSimulation } from './quadSimulation';
import type { Simulation } from './types';

// A new simulation for any drone (a standard one or one made in the editor).
export function createSimulation(drone: Drone): Simulation {
  return drone.type === 'quad' ? new QuadSimulation(drone) : new AirplaneSimulation(drone);
}
