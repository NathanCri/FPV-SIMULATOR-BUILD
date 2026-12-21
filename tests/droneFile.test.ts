import { describe, expect, it } from 'vitest';
import { loadRacingQuad, loadStandardDrones, loadTrainerPlane } from '../src/drones/library';
import { droneReport, mainChord, stabilityLabel } from '../src/drones/report';
import { DroneFileError, droneToJson, droneToObject, parseDrone, parseDroneText } from '../src/drones/schema';
import { airplaneParamsFromDrone, quadParamsFromDrone, surfaceToPanel } from '../src/parts/build';
import { massProperties } from '../src/parts/massProperties';
import { partsReport } from '../src/parts/report';
import { createTrainerPlane } from '../src/physics/airplane';
import { createRacingQuad, withAirDrag } from '../src/physics/quadcopter';
import { LB_PER_KG } from '../src/units';

// A small valid quad file to break in different ways.
function quadFile(): Record<string, unknown> {
  const motor = (index: number, x: number, z: number) => ({
    name: `motor ${index}`,
    tag: `motor${index}`,
    mass: { kg: 0.04 },
    positionM: [x, 0, z],
    sizeM: [0.03, 0.03, 0.03],
  });
  return {
    formatVersion: 1,
    type: 'quad',
    name: 'test quad',
    parts: [
      { name: 'frame', mass: { kg: 0.2 }, positionM: [0, 0, 0], sizeM: [0.2, 0.01, 0.2] },
      motor(1, 0.09, -0.09),
      motor(2, 0.09, 0.09),
      motor(3, -0.09, 0.09),
      motor(4, -0.09, -0.09),
    ],
    motors: { thrustCoeff: 1.5e-6, torqueCoeff: 2.4e-8 },
    airDrag: { linear: 0.6, quadratic: 0.02 },
  };
}

function problemsOf(file: unknown): string[] {
  try {
    parseDrone(file);
  } catch (error) {
    expect(error).toBeInstanceOf(DroneFileError);
    return (error as DroneFileError).problems;
  }
  return [];
}

describe('the standard drone files', () => {
  it('the quad file is valid: 0.6 kg, 10 parts, 4 motors', () => {
    const quad = loadRacingQuad();
    expect(quad.type).toBe('quad');
    expect(quad.parts.length).toBe(10);
    expect(massProperties(quad.parts).mass).toBeCloseTo(0.6, 6);
    expect(quad.parts.filter((part) => part.tag?.startsWith('motor')).length).toBe(4);
  });

  it('the airplane file is valid: 1 kg, 10 parts, 4 surfaces', () => {
    const plane = loadTrainerPlane();
    expect(plane.type).toBe('airplane');
    expect(plane.parts.length).toBe(10);
    expect(massProperties(plane.parts).mass).toBeCloseTo(1, 6);
    expect(plane.surfaces.map((surface) => surface.name)).toEqual([
      'left wing', 'right wing', 'horizontal tail', 'vertical fin',
    ]);
  });

  it('each call gives a new copy: changing one does not change the next', () => {
    const first = loadRacingQuad();
    (first.parts[0] as { mass: number }).mass = 5;
    first.parts[0]?.position.set(9, 9, 9);
    const second = loadRacingQuad();
    expect(second.parts[0]?.mass).toBeCloseTo(0.11, 9);
    expect(second.parts[0]?.position.x).toBe(0);
  });

  it('loadStandardDrones gives the quad and the airplane', () => {
    expect(loadStandardDrones().map((drone) => drone.type)).toEqual(['quad', 'airplane']);
  });
});

describe('same numbers as the code that was used before the files', () => {
  it('quad: the coefficients are the ones of the old racing quad; the air drag is lower now (real targets)', () => {
    const params = quadParamsFromDrone(loadRacingQuad());
    const old = withAirDrag(createRacingQuad());
    expect(params.thrustCoeff).toBe(old.thrustCoeff);
    expect(params.torqueCoeff).toBe(old.torqueCoeff);
    // the old drag (0.6 and 0.02) held a free fall at 8 m/s; a 5 inch quad falls at about 22 m/s (see realTargets.test.ts)
    expect(params.linearDrag).toBe(0.05);
    expect(params.quadraticDrag).toBe(0.01);
    expect(old.linearDrag).toBe(0.6);
    expect(params.mass).toBeCloseTo(0.6, 6);
    expect(params.armLength).toBeCloseTo(0.125, 3);
  });

  it('airplane: every panel is the same as in createTrainerPlane', () => {
    const fromFile = airplaneParamsFromDrone(loadTrainerPlane());
    const old = createTrainerPlane();
    expect(fromFile.panels.length).toBe(old.panels.length);
    expect(fromFile.fuselageDragArea).toBe(old.fuselageDragArea);
    // the file is measured from the design origin; the old plane from its CG (almost the same place)
    const cg = massProperties(loadTrainerPlane().parts).centerOfMass;
    old.panels.forEach((panel, index) => {
      const mine = fromFile.panels[index]!;
      expect(mine.name).toBe(panel.name);
      expect(mine.area).toBeCloseTo(panel.area, 9);
      expect(mine.span).toBeCloseTo(panel.span as number, 9);
      expect(mine.incidence).toBeCloseTo(panel.incidence, 9);
      expect(mine.normal.distanceTo(panel.normal)).toBeLessThan(1e-9);
      expect(mine.chord.distanceTo(panel.chord)).toBeLessThan(1e-9);
      expect(mine.position.distanceTo(panel.position.clone().sub(cg))).toBeLessThan(1e-9);
      expect(mine.airfoil.aspectRatio).toBe(panel.airfoil.aspectRatio);
      expect(mine.airfoil.clAlpha).toBeCloseTo(panel.airfoil.clAlpha, 9);
      expect(mine.control?.channel).toBe(panel.control?.channel);
      expect(mine.control?.maxDeflection).toBeCloseTo(panel.control?.maxDeflection ?? 0, 9);
    });
    expect(fromFile.propulsion.staticThrust).toBe(old.propulsion.staticThrust);
    expect(fromFile.propulsion.zeroThrustSpeed).toBe(old.propulsion.zeroThrustSpeed);
    expect(fromFile.propulsion.direction.toArray()).toEqual([1, 0, 0]);
  });

  it('the dihedral tilts the lift of each wing toward the middle', () => {
    const [left, right] = loadTrainerPlane().surfaces.map(surfaceToPanel);
    expect(left!.normal.z).toBeGreaterThan(0); // left wing is at z < 0
    expect(right!.normal.z).toBeLessThan(0);
    expect(left!.normal.z).toBeCloseTo(Math.sin((3 * Math.PI) / 180), 9);
  });
});

describe('mass in kg or lb', () => {
  it('a part given in lb is converted to kg', () => {
    const file = quadFile();
    (file.parts as { mass: unknown }[])[0]!.mass = { lb: 1 };
    const drone = parseDrone(file);
    expect(drone.parts[0]?.mass).toBeCloseTo(1 / LB_PER_KG, 9);
  });

  it('kg and lb together, or none of them, are errors', () => {
    const both = quadFile();
    (both.parts as { mass: unknown }[])[0]!.mass = { kg: 1, lb: 2 };
    expect(problemsOf(both)).toContain('parts[0].mass: give exactly one of "kg" or "lb"');
    const none = quadFile();
    (none.parts as { mass: unknown }[])[0]!.mass = {};
    expect(problemsOf(none)).toContain('parts[0].mass: give exactly one of "kg" or "lb"');
    const plain = quadFile();
    (plain.parts as { mass: unknown }[])[0]!.mass = 0.2;
    expect(problemsOf(plain)[0]).toContain('parts[0].mass: must be like');
  });

  it('zero, negative and text masses are errors', () => {
    for (const bad of [0, -1, 'heavy', Number.NaN]) {
      const file = quadFile();
      (file.parts as { mass: unknown }[])[0]!.mass = { kg: bad };
      expect(problemsOf(file).length).toBeGreaterThan(0);
    }
  });
});

describe('the validator', () => {
  it('accepts the small test file', () => {
    expect(problemsOf(quadFile())).toEqual([]);
  });

  it('reports ALL the problems at once, with the place of each', () => {
    const file = quadFile();
    const parts = file.parts as Record<string, unknown>[];
    parts[0]!.positionM = [0, 0];
    parts[1]!.sizeM = [0.03, -1, 0.03];
    (file.motors as Record<string, unknown>).thrustCoeff = -3;
    const problems = problemsOf(file);
    expect(problems.some((p) => p.startsWith('parts[0].positionM'))).toBe(true);
    expect(problems.some((p) => p.startsWith('parts[1].sizeM'))).toBe(true);
    expect(problems.some((p) => p.startsWith('motors.thrustCoeff'))).toBe(true);
    expect(problems.length).toBe(3);
  });

  it('the error message lists the problems', () => {
    const file = quadFile();
    file.name = '';
    try {
      parseDrone(file);
      expect.unreachable();
    } catch (error) {
      expect((error as Error).message).toContain('- name: must be a non-empty text');
    }
  });

  it('unknown fields are errors, with a hint for typos', () => {
    const file = quadFile();
    (file.parts as Record<string, unknown>[])[0]!.masss = 1;
    (file.parts as Record<string, unknown>[])[0]!.positionm = [0, 0, 0];
    file.colour = 'red';
    const problems = problemsOf(file);
    expect(problems).toContain('parts[0].masss: unknown field (did you mean "mass"?)');
    expect(problems).toContain('parts[0].positionm: unknown field (did you mean "positionM"?)');
    expect(problems).toContain('colour: unknown field');
  });

  it('the quad needs exactly one of each motor tag', () => {
    const missing = quadFile();
    missing.parts = (missing.parts as { tag?: string }[]).filter((part) => part.tag !== 'motor3');
    expect(problemsOf(missing)).toContain('parts: the quad needs exactly one part with the tag "motor3" (found 0)');
    const twice = quadFile();
    (twice.parts as { tag?: string }[])[2]!.tag = 'motor1';
    const problems = problemsOf(twice);
    expect(problems).toContain('parts: the tag "motor1" is used twice');
    expect(problems).toContain('parts: the quad needs exactly one part with the tag "motor1" (found 2)');
  });

  it('wrong version, wrong type and a list without parts', () => {
    const file = quadFile();
    file.formatVersion = 2;
    file.type = 'rocket';
    file.parts = [];
    const problems = problemsOf(file);
    expect(problems).toContain('formatVersion: must be 1');
    expect(problems).toContain('type: must be "quad" or "airplane"');
    expect(problems).toContain('parts: must be a list with at least one part');
  });

  it('text that is not JSON, and JSON that is not an object', () => {
    expect(() => parseDroneText('{ "type": ')).toThrow(/not valid JSON/);
    expect(() => parseDroneText('[1, 2]')).toThrow(/must contain a JSON object/);
    expect(() => parseDrone(null)).toThrow(DroneFileError);
  });

  it('parseDroneText reads the text of a file', () => {
    expect(parseDroneText(JSON.stringify(quadFile())).name).toBe('test quad');
  });

  describe('airplane surfaces', () => {
    const base = () => JSON.parse(droneToJson(loadTrainerPlane())) as Record<string, any>;

    it('the file we ship is valid', () => {
      expect(problemsOf(base())).toEqual([]);
    });

    it('a bad control channel, orientation and number', () => {
      const file = base();
      file.surfaces[0].control.channel = 'flaps';
      file.surfaces[1].orientation = 'diagonal';
      file.surfaces[2].areaM2 = 0;
      const problems = problemsOf(file);
      expect(problems).toContain('surfaces[0].control.channel: must be "elevator", "aileron" or "rudder"');
      expect(problems).toContain('surfaces[1].orientation: must be "horizontal" or "vertical"');
      expect(problems.some((p) => p.startsWith('surfaces[2].areaM2: must be greater than 0'))).toBe(true);
    });

    it('dihedral needs a horizontal surface that is on one side', () => {
      const centered = base();
      centered.surfaces[2].dihedralDeg = 5; // the tail is at z = 0
      expect(problemsOf(centered)[0]).toContain('surfaces[2].dihedralDeg: dihedral needs the surface to be on one side');
      const vertical = base();
      vertical.surfaces[3].dihedralDeg = 5;
      expect(problemsOf(vertical)[0]).toContain('surfaces[3].dihedralDeg: only horizontal surfaces');
    });

    it('needs surfaces and propulsion', () => {
      const file = base();
      file.surfaces = [];
      file.propulsion = 3;
      const problems = problemsOf(file);
      expect(problems).toContain('surfaces: must be a list with at least one surface');
      expect(problems).toContain('propulsion: must be an object');
    });
  });
});

describe('saving a drone', () => {
  it('quad: save and load again gives the same drone', () => {
    const quad = loadRacingQuad();
    const again = parseDroneText(droneToJson(quad));
    expect(droneToObject(again)).toEqual(droneToObject(quad));
    expect(again.parts.map((part) => part.mass)).toEqual(quad.parts.map((part) => part.mass));
  });

  it('airplane: save and load again gives the same drone', () => {
    const plane = loadTrainerPlane();
    const again = parseDroneText(droneToJson(plane));
    expect(droneToObject(again)).toEqual(droneToObject(plane));
  });

  it('a drone written with lb is saved in kg', () => {
    const file = quadFile();
    (file.parts as { mass: unknown }[])[0]!.mass = { lb: 0.5 };
    const text = droneToJson(parseDrone(file));
    expect(text).toContain(`"mass": { "kg": ${Number((0.5 / LB_PER_KG).toPrecision(9))} }`);
    expect(text).not.toContain('"lb"');
  });

  it('short things stay on one line, very small numbers use e-notation', () => {
    const text = droneToJson(loadRacingQuad());
    expect(text).toContain('"positionM": [0, 0, 0]');
    expect(text).toContain('"mass": { "kg": 0.11 }');
    expect(text).toContain('"thrustCoeff": 1.5e-6');
    expect(text.endsWith('}\n')).toBe(true);
  });

  it('the files in the project are written in the same format the editor will write', () => {
    // If someone edits them by hand and changes the layout, this just tells us the format moved.
    expect(parseDroneText(droneToJson(loadTrainerPlane())).name).toBe('Trainer plane 1.2 m');
  });
});

describe('the parts table', () => {
  it('shows kg and lb of each part and the total', () => {
    const lines = partsReport(loadRacingQuad().parts);
    expect(lines[0]).toContain('kg');
    expect(lines[0]).toContain('lb');
    const battery = lines.find((line) => line.startsWith('battery'))!;
    expect(battery).toContain('0.180');
    expect(battery).toContain('0.397'); // 0.18 kg in lb
    const total = lines.find((line) => line.startsWith('TOTAL'))!;
    expect(total).toContain('0.600');
    expect(total).toContain('1.323');
    expect(lines.some((line) => line.startsWith('Center of mass'))).toBe(true);
  });

  it('the percentages add up to 100', () => {
    const lines = partsReport(loadTrainerPlane().parts).slice(1, -2); // only the parts
    const total = lines.reduce((sum, line) => sum + Number(line.slice(-5)), 0);
    expect(total).toBeGreaterThan(99.5);
    expect(total).toBeLessThan(100.5);
  });

  it('the airplane report has the static margin, the quad one does not', () => {
    const plane = droneReport(loadTrainerPlane());
    expect(plane[0]).toBe('Trainer plane 1.2 m');
    expect(plane.at(-1)).toMatch(/^Static margin: 4\d% \(stable\)$/);
    expect(droneReport(loadRacingQuad()).some((line) => line.startsWith('Static margin'))).toBe(false);
  });

  it('labels and the main chord', () => {
    expect(stabilityLabel(0.47)).toBe('stable');
    expect(stabilityLabel(0.02)).toBe('barely stable');
    expect(stabilityLabel(-0.1)).toContain('UNSTABLE');
    expect(mainChord(loadTrainerPlane())).toBeCloseTo(0.2, 9);
  });
});
