# Project conventions

## Units (SI only)
- Mass: kg. Length: m. Time: s. Force: N. Angles: radians.
- Pounds (lb), km/h, mph, feet and degrees exist ONLY in the UI, converted at display time.

## Coordinate system (right-handed)
- World: +y is UP. Gravity = (0, -9.81, 0) m/s². The ground is y = 0.
- Body (the drone): +x forward, +y up, +z right.
- Positive rotations follow the right-hand rule.

## Time
- Physics runs at a fixed step: dt = 1/500 s, independent of screen FPS.

## Code
- File names, folders, functions and variables.
- Every physics formula must have a test in tests/.

## Orientation
- The drone orientation is a unit quaternion q.
- q rotates vectors from the BODY frame to the WORLD frame.
- Composition: q = qB * qA means "apply qA first, then qB" (order matters).


## Orientation (quaternions)
- A quaternion q = (x, y, z, w) stores one rotation as an axis and an angle.
- Why quaternions: they do not suffer from gimbal lock (unlike Euler angles), and two rotations are combined with a single multiplication.
- The drone orientation is a unit quaternion q (normalize it after every integration step).
- q rotates vectors from the BODY frame to the WORLD frame.
- Composition: q = qB * qA means "apply qA first, then qB".
- ORDER MATTERS: 90° around x and then 90° around y is NOT the same as 90° around y and then x. See tests/rotation.test.ts ("the order of rotations matters").


## Rotational dynamics (rigid body)
- Translation uses mass: F = m·a. Rotation uses the moment of inertia I, which says how much the body resists turning around each axis: τ = I·α (torque = inertia × angular acceleration).
- A heavy part far from the center increases I, so the drone turns slower around that axis.
- For now we assume the body axes are the principal axes of inertia: one inertia per axis, I = (Ixx, Iyy, Izz) in kg·m². This is exact for a box and a good approximation for a symmetric drone. The full inertia tensor computed from the parts comes in Phase 7.
- Angular velocity ω and torque τ are expressed in the BODY frame, in rad/s and N·m.
- Euler's rotation equations, I·dω/dt = τ − ω × (I·ω), one per axis:
  - Ixx·dωx/dt = τx − (Izz − Iyy)·ωy·ωz
  - Iyy·dωy/dt = τy − (Ixx − Izz)·ωz·ωx
  - Izz·dωz/dt = τz − (Iyy − Ixx)·ωx·ωy
- The term ω × (I·ω) is the gyroscopic effect: when the three inertias differ, spinning around two axes at once creates an acceleration with no torque applied. It is what makes a body flip when it spins around its intermediate axis (test 4).
- A body with equal inertia on all axes (a sphere) has no gyroscopic effect.
- Solid box of mass m and sides sx (x), sy (y), sz (z): Ixx = m·(sy² + sz²)/12, Iyy = m·(sx² + sz²)/12, Izz = m·(sx² + sy²)/12.
- Code: src/physics/rigidBody.ts. Tests: tests/rigidBody.test.ts.


## Orientation update
- dq/dt = ½·q ⊗ (ω_body, 0). In code we use the exact step for a constant ω: q_new = q ⊗ Δq, where Δq is a rotation of |ω|·dt around ω/|ω|.
- ω is in the BODY frame, so the increment multiplies q on the RIGHT.
- Always normalize q after each step.
- Order inside one step: update ω from the torque with RK4, then advance q using the average of the old and new ω (second-order accurate).
- Check for the physics: with no torque, the rotational energy and the angular momentum (in the WORLD frame) must stay constant. See tests/rotationDynamics.test.ts.


## Quadcopter (X configuration)
- Motors seen from above (+x forward, +z right): M1 front-left, M2 front-right, M3 back-right, M4 back-left.
- Each motor: thrust = kT·ω² along +y of the BODY frame; reaction torque = kQ·ω² around the vertical axis.
- Neighbors spin in opposite directions, diagonals spin the same way (M1, M3: reaction +y; M2, M4: reaction −y), so equal speeds give zero yaw torque.
- Thrust torque: τ = r × F with r = (x, 0, z) and F = (0, T, 0), so τx = −z·T and τz = x·T.
- Right motors faster → roll to the left (τx < 0). Front motors faster → nose up (τz > 0). M1+M3 faster → yaw around +y (τy > 0).
- Hover: 4·kT·ω² = m·g, so ω_hover = sqrt(m·g / (4·kT)).
- Code: src/physics/quadcopter.ts. Tests: tests/quadcopter.test.ts.


## Motors and mixer
- A motor cannot change speed instantly: d(speed)/dt = (target − speed)/τ, with τ = 0.03 s for the racing motor. We use the exact solution for a constant target, so the result does not depend on dt.
- The target speed is limited to [0, maxSpeed] (3000 rad/s ≈ 28,600 rpm). A motor can never push downward.
- The mixer is the inverse of thrustAndTorque(): command (total thrust in N, torque vector in N·m) → motor speeds.
  - Torque vector in the BODY frame: x = roll, y = yaw, z = pitch.
  - T1 = (F + τx/a + τz/a + τy/c)/4, T2 = (F − τx/a + τz/a − τy/c)/4, T3 = (F − τx/a − τz/a + τy/c)/4, T4 = (F + τx/a − τz/a − τy/c)/4, where a = armLength/√2 and c = kQ/kT.
  - Motor speed = sqrt(max(T, 0) / kT).
- Order inside one vehicle step: the motors move toward their targets first, then the body moves with the new motor speeds.
- Code: src/physics/motors.ts, src/physics/vehicle.ts, src/control/mixer.ts. Tests: tests/motors.test.ts, tests/vehicle.test.ts, tests/mixer.test.ts.


## Attitude controller (angle mode)
- Pilot angles: roll > 0 banks to the right, pitch > 0 raises the nose, yaw is the heading around the world +y axis. Target orientation = yaw, then roll, then pitch (targetOrientation in src/control/attitude.ts).
- Orientation error = q⁻¹ ⊗ q_target, as a rotation vector in the BODY frame, always by the shortest way (negate the quaternion if w < 0).
- Cascade: angle error → P → desired rate (limited to maxRate) → PID on the rate error → angular acceleration α (rad/s²) → torque τ = I·α + ω × (I·ω).
- Gains are in terms of acceleration, so they do not depend on the inertia of the drone.
- The integral term of every PID has a limit (anti-windup). Keep ki small: a large ki charges up during big disturbances and leaves a slow tail.
- Order in one control tick: controller → mixer → motors (with delay) → body.
- Code: src/control/pid.ts, src/control/attitude.ts. Tests: tests/pid.test.ts, tests/attitude.test.ts.


## Flying the quad (keyboard, angle mode)
- Keys: W/S climb/descend, A/D turn left/right, Up/Down arrows fly forward/backward (nose down/up), Left/Right arrows bank, R reset, Space pause.
- Keys move virtual sticks smoothly (4 per second). The sticks are in [-1, 1]; roll and pitch sticks command up to 30° of tilt, the yaw stick turns the target heading at up to 2 rad/s.
- Yaw is positive counter-clockwise seen from above (rotation around +y).
The base createRacingQuad() has no drag (so the physics tests stay exact). The simulation reads the drag from airDrag in src/drones/racing-quad.json (c1 = 0.6, c2 = 0.02).
- Air drag: F = −(c1 + c2·|v|)·v. The base racing quad has no drag (so the physics tests stay exact); withAirDrag() adds c1 = 0.6 N·s/m and c2 = 0.02 N·s²/m² for flying.
- Ground: the body center rests at 0.03 m. The quad cannot go below it, vertical speed is zeroed and horizontal speed dies out with a 0.15 s time constant.
- Units for display only: 1 kg = 2.20462 lb, 1 m = 3.28084 ft, 1 m/s = 3.6 km/h = 2.23694 mph.
- Code: src/control/pilot.ts, src/control/flightController.ts, src/physics/ground.ts, src/units.ts, src/render/quadModel.ts, src/main.ts.

## Cameras, HUD and telemetry

- Cameras live in `src/render/cameras.ts`. Each mode (chase, fpv, fixed) has a target pose computed from the vehicle state; `CameraRig` smooths the movement. The FPV camera is rigid (no smoothing).
- Flight data (altitude, speed, roll, pitch, heading) is computed in ONE place: `src/telemetry/flightData.ts`, always in SI units and radians. Conversions happen only when drawing.
- Roll is positive with the right side down. Pitch is positive with the nose up. Heading is positive when turning left, seen from above.
- Telemetry is recorded at 20 Hz (not at every physics step) and keeps the last 60 s. CSV angles are in degrees.
- The HUD is drawing only: it must never change the simulation.

## Wing aerodynamics

- Everything is in SI units. Air density is `AIR_DENSITY = 1.225` kg/m³ (`src/physics/constants.ts`). Dynamic pressure q = ½·ρ·V².
- Angle of attack α is the angle between the chord of the surface and the air that hits it. Positive α = the front edge is up relative to the airflow.
- Lift coefficient: CL = (1 − σ)·linear + σ·flat plate. Linear: CL = cl0 + clAlpha·α. Flat plate: CL = 2·sinα·cosα. σ is a smooth switch around the stall angle (`blendSharpness` tells how abrupt it is), so there is no jump at the stall.
- Lift slope of a finite wing: clAlpha = π·AR / (1 + √(1 + (AR/2)²)). A short wing (small aspect ratio AR) gives less lift per radian.
- Drag coefficient: parasite drag + induced drag CL²/(π·e·AR), blended into the flat plate 2·sin²α after the stall.
- The trainer wing stalls at 15°. Its peak CL is about 0.9, at about 13°.
- Lift is perpendicular to the airflow. Drag is along the airflow, opposite to the motion.
- Code: src/physics/aerodynamics.ts. Tests: tests/aerodynamics.test.ts.

## Airplane (rigid body with panels)

- The airplane uses the SAME state as the quad (position, velocity, quaternion, angular velocity), so integration, telemetry, cameras and HUD work for both.
- It is a rigid body with aerodynamic PANELS: left wing, right wing, horizontal tail, vertical fin. Each panel has a position (from the center of mass), a chord direction, a normal, an area and an airfoil.
- Every panel feels its OWN airflow: v + ω × r (the speed of the body plus the speed caused by the rotation at that point). That is how damping and stability appear by themselves: when the plane pitches up, the tail moves down, feels more angle of attack and pushes the nose back. There are no extra "stability formulas".
- Panel angle of attack: α = atan2(−w, u) + incidence + control deflection, where (u, w) is the airflow along the chord and along the normal.
- Dihedral: the wing tips are higher than the roots. The lift of each wing leans a little toward the middle of the plane, which gives roll stability.
- Fuselage drag is one number: the drag area `fuselageDragArea` (m²), the drag coefficient times the frontal area.
- Trainer (from `src/drones/trainer-plane.json`): 1 kg, wing 1.2 m span with area 0.24 m² (aspect ratio 6), tail area 0.04 m², fin area 0.02 m², dihedral 3°, wing incidence +3°, tail incidence −4°.
- `trimGlide` finds the speed of a steady glide (about 12.4 m/s, α about 2.7°, lift/drag about 7). `trimLevelFlight` finds the speed, the thrust and the angle for level flight (about 12.4 m/s with throttle about 0.70); it includes the pitching moment of the thrust.
- Code: src/physics/airplane.ts. Tests: tests/airplane.test.ts, tests/airplaneControls.test.ts.

## Airplane controls and propeller

- Controls: throttle 0..1, elevator +1 = stick back = nose up, aileron +1 = roll right (right side down), rudder +1 = nose turns right.
- A control surface does not move a drawing: it changes the angle of attack of its panel. `effect` is the change at input +1, and it already counts that a real flap is less effective than a moving panel.
- Trainer effects: elevator −6° (stick back pushes the tail down), ailerons +4° on the left wing and −4° on the right (opposite sides), rudder −15°.
- Propeller thrust: T = Tstatic·r·(r − Va/V0). r = throttle, Va = airspeed along the propeller axis, V0 = speed where the thrust is 0 at full throttle. Never negative (a windmilling propeller is ignored). Trainer: Tstatic = 10 N, V0 = 25 m/s.
- The thrust is applied at the position of the motor. If the motor is above or below the center of mass, it makes a pitching moment.
- Code: src/physics/airplane.ts. Tests: tests/airplaneControls.test.ts.

## Airplane on the ground

- The center of mass rests 0.1 m above the ground (`PLANE_GROUND_CLEARANCE`), so the wheels touch.
- Crash: touching the ground with a sink rate above 3 m/s (`MAX_LANDING_SINK_RATE`) or tilted more than 35°.
- On the ground there is rolling friction, and the wheels keep the wings level.
- `FlightStatus` is `'flying'`, `'landed'` or `'crashed'`.
- Altitude on the screen is measured from the ground of each vehicle (`groundOffset`): 0.03 m for the quad, 0.1 m for the airplane.
- Code: src/physics/airplaneGround.ts. Tests: tests/airplaneGround.test.ts.

## Flying the airplane (keyboard)

- Keys: W/S throttle (it stays where you leave it), X throttle to zero, Up/Down arrows nose down/up (like a real stick: forward = nose down), Left/Right arrows roll, A/D rudder, F start flying at 25 m, M assisted/manual, R back to the runway.
- The sticks move smoothly (they reach the key position in about 0.2 s and come back to the center faster). The stick range is limited: elevator 0.8, aileron 0.6, rudder 0.6 of the full deflection. Throttle goes from 0 to full in 2.5 s.
- ASSISTED mode (default): the roll stick asks for a bank angle (up to ±45°). The pitch stick asks for a CLIMB RATE (up to ±3 m/s). With the stick centered the plane holds its altitude. A plane that is not touched does not climb by itself.
- Assist details: bank compensation (more elevator in a turn, so the plane does not lose altitude), stall protection (if α goes above 7° the assist pushes the nose down), and on the ground the nose stays down until you pull.
- MANUAL mode (key M): the sticks move the control surfaces directly, as in a real plane. The plane can stall.
- Code: src/control/airplanePilot.ts, src/control/airplaneAssist.ts. Tests: tests/airplanePilot.test.ts, tests/airplaneAssist.test.ts.

## Vehicles and simulations

- `main.ts` only talks to the `Simulation` interface (`src/simulations/types.ts`). The physics, the keyboard, the 3D model, the cameras and the table of parts of each vehicle are inside its simulation: `QuadSimulation` and `AirplaneSimulation`.
- A simulation has: title, model, cameras, mass, groundOffset, hasRunway, controlKeys, help, partLines, state, motorSpeeds, maxMotorSpeed, reset(), handleKey(), step(), updateModel(), infoLines().
- Each vehicle has its own camera config (`QUAD_CAMERAS`, `PLANE_CAMERAS` in src/render/cameras.ts): chase distance, height and field of view, the FPV camera position and tilt, and the place of the fixed camera.
- Keys that are not about one vehicle: V switch vehicle, C camera, H HUD, P table of parts, E export CSV, R reset, Space pause.
- To add a new vehicle: write a new class that implements `Simulation` and add it to the list in `main.ts`. Nothing else changes.
- Code: src/simulations/. Tests: tests/simulations.test.ts.

## Parts, center of mass and inertia

- A drone is a list of PARTS. A part has: name, mass (kg), position (m), size (m, a box around the part, used for its inertia) and an optional tag.
- Total mass = sum of the masses. Center of mass (CG) = Σ(mass·position) / total mass.
- Inertia: each part is a box (I = m/12·(b² + c²) around its own center), moved to the CG with the parallel axis theorem. The result is a full tensor.
- The physics uses the diagonal of the tensor (the principal moments). For a symmetric drone the off-diagonal terms are zero. `inertiaAsymmetry` tells how far a design is from that.
- The design frame: +x forward, +y up, +z right. The origin can be anywhere (for example the nose). The physics always measures everything from the CG.
- When a part moves, the CG moves, and the wings, tail and motors are in other places relative to the CG. That is what changes the flight.
- Code: src/parts/massProperties.ts. Tests: tests/massProperties.test.ts.

## From parts to physics

- Quad (`buildQuad`): the motors are the parts with the tags `motor1` (front left), `motor2` (front right), `motor3` (back right) and `motor4` (back left). Their positions are measured from the CG. `armLength` is the mean horizontal distance of the motors to the CG.
- Quad mixer: with perfect X motors, the simple mixer is used. With real motor positions, `mixGeneral` solves a 4×4 system (total thrust, roll torque, pitch torque, yaw torque) with Gaussian elimination. A battery that is not in the middle makes the motors turn at different speeds even in hover.
- Airplane (`buildAirplane`): the panel positions and the motor position are measured from the CG. Mass and inertia come from the parts. The surfaces, the motor and the fuselage drag come from the drone file.
- Static margin = distance from the CG to the neutral point, divided by the wing chord. Positive = stable (the tail wins), negative = unstable (the plane flips). Model airplanes usually have 5% to 15%. The trainer has about 47%.
- The neutral point is found by changing α a little and looking at the pitching moment and the lift (`neutralPointOffset`).
- Battery 5 cm forward: the plane flies faster with a smaller angle. 5 cm back: slower. Heavy tail: the margin becomes negative and the plane tumbles.
- Code: src/parts/build.ts, src/physics/airplaneStability.ts, src/control/mixer.ts. Tests: tests/partsToPhysics.test.ts.

## Drone files (JSON)

- Each drone is a JSON file in `src/drones` (`racing-quad.json`, `trainer-plane.json`). Edit the file and the drone changes. The format is explained in `src/drones/README.md`.
- Every number with a unit has the unit in its name: `positionM`, `sizeM`, `areaM2`, `spanM`, `staticThrustN`, `zeroThrustSpeedMs`, `incidenceDeg`, `dihedralDeg`, `effectDeg`.
- Mass is `{ "kg": 0.11 }` or `{ "lb": 0.24 }` (exactly one). It is converted to kg when the file is read. The physics never sees pounds.
- Positions are `[x, y, z]` = `[forward, up, right]`.
- Unknown fields are errors, so a typo does not silently become a default. The loader reports ALL the problems at once, with the place of each one (`parts[3].mass: ...`).
- `droneToJson` saves a drone (always in kg). Reading and saving again gives the same drone.
- Every `load...` function in `src/drones/library.ts` gives a fresh copy, so the caller can change it freely.
- To add a drone: copy a file, change it, and add a `load...` function in `library.ts`.
- The table of parts (key P) shows each part in kg and lb, the percentage of the total, the CG and, for airplanes, the static margin.
- Code: src/drones/schema.ts, src/drones/library.ts, src/drones/report.ts, src/parts/report.ts. Tests: tests/droneFile.test.ts.

## Drone editor (core)

- Edit operations live in `src/editor/edit.ts`. They never change the drone you give them: they return a new one. An invalid result throws an `EditError` with a message that can be shown on the screen.
- A part and the things fixed to it move together. A surface or the motor has `attachedTo` = the tag of its part (`wing`, `tail`, `fin`, `motor`). Moving the `wing` part moves both wing halves.
- Surface size: aspect ratio = span / chord. Resizing a surface also resizes its part box and, by default, scales its mass with the area.
- The live numbers (`src/editor/analysis.ts`) come from the same functions as the simulation: static margin, glide, level flight, stall speed, hover power. Findings are `warning` (it flies, but badly) or `error` (it will not fly).
- Code: src/editor/edit.ts, src/editor/analysis.ts. Tests: tests/editor.test.ts, tests/analysis.test.ts.

- The editor screen is `src/editor/editorPanel.ts` (key B). It only draws and reads fields: every change goes through `EditorState` (`src/editor/editorState.ts`) and the functions of edit.ts, which validate it. `EditorState` has no screen in it, so it is tested.
- Lengths are shown in cm and masses in kg or lb (both are always visible); the drone itself always keeps SI units.
- "Fly this design" builds a new simulation with `createSimulation(drone)` (src/simulations/factory.ts) and replaces the vehicle of the same type. The simulation keeps its `drone`, so the editor starts from what is flying.
- While the editor is open the simulation is paused and the vehicle keys are ignored.

- Tail types (`setTailType`, `detectTailType` in src/editor/edit.ts): conventional, t-tail and canard. The wing and tail parts are found by their tags `wing` and `tail`. A canard goes 32 cm in front of the wing with incidence +7°; its elevator effect changes sign (stick back must always raise the nose) and the battery moves 10 cm forward. Going back moves it back. A T-tail only changes the height: there is no wing wake in the model.
- The analysis moves each control and checks the direction: elevator (nose up is positive about +z), ailerons (+x), rudder (negative about +y). A control that turns the airplane the wrong way is an `error` finding (`reversed-elevator`, `reversed-ailerons`, `reversed-rudder`).
- Tests: tests/tailTypes.test.ts.

## Wind and gusts (Phase 9)

- The wind is a **world-frame air velocity** (m/s). Everything aerodynamic uses the velocity **relative to the air**: `velocity - wind`. Ground speed (what the vehicle does over the ground) and airspeed (what the wings and the drag feel) are different numbers; the HUD shows both.
- `src/physics/wind.ts` owns the model: `WindSettings { name, speed, fromDeg, gust }`, `WIND_PRESETS` (calm, light breeze, moderate wind, strong wind), `windShear(height)` and `class Wind` with `at(time, height)`.
- `fromDeg` is where the wind comes from, measured from the vehicle's start heading (+x). 0 = headwind, 90 = from the right. The mean wind vector is `(-cos(from), 0, -sin(from)) * speed`.
- Gusts are a sum of 6 sines per axis (0.08-1.2 Hz, amplitude proportional to f^(-1/3)), normalised so the RMS equals `gust`; vertical gusts are half as strong. The phases come from a seeded PRNG (mulberry32), so **the wind is a pure function of time and seed**: same seed, same flight, and `reset()` replays the same gusts.
- Height shear: `(max(h, 1) / 10) ^ 0.2`, clamped to [0.55, 1.6]. The wind speed in the settings is the one at 10 m.
- Physics functions take an optional last argument `wind` (default `NO_WIND`), so old calls and tests keep working: `stepQuad(..., dt, wind)`, `stepVehicle(..., dt, wind)`, `stepAirplane(plane, state, dt, controls, wind)`.
- Simulations own a `Wind`, the current `air` vector and a `time`. `setWind(wind)` is part of the `Simulation` interface. `step()` advances `time` and samples the wind at the vehicle's height. `reset()` sets `time` back to 0.
- The airplane assist needs the **air-relative** velocity for its stall protection (`update(..., airVelocity)`), not the ground velocity.
- Key `N` cycles the presets (new seed each time). The presets are small on purpose: the trainer flies at about 12 m/s, so 7 m/s is already a strong wind for it.

## Camera effects (Phase 9)

- `src/render/cameraDynamics.ts` holds the camera "feel". Cameras are still computed by `targetPose` in `cameras.ts`; the effects are extra arguments, so with no effects the poses are exactly the old ones.
- **FPV soft mount:** the camera is a mass on a damped spring (`Spring`, `x'' = w^2 (target - x) - 2 zeta w x'`) for pitch, roll and lift. The input is the acceleration of the vehicle in its **body axes** (x forward, y up, z right), in m/s2, **without gravity** (hovering or steady flight is 0). Forward acceleration tilts the view up, upward acceleration pushes the camera down, side acceleration leans the view the other way. The gains and frequencies are in `MOUNT`.
- **Vibration:** a deterministic sum of sines of the time (`vibration(time, channel)`), multiplied by `throttle^2`. No random numbers, so the same flight looks the same.
- **Speed:** the FPV field of view opens by up to `fovPerSpeed` degrees at `fovFullSpeed` m/s.
- **Chase camera:** it follows the heading, plus `chasePitchFollow` and `chaseRollFollow` (in `CameraConfig`) of a smoothed pitch and roll of the vehicle (rate 7 1/s): nose up puts the camera lower behind it, banking banks the camera.
- **Levels:** `CameraEffects` = off / subtle (0.5) / normal (1) / strong (1.8), key `K`. `off` is the old camera.
- `CameraRig.update(state, dt, { simDt, throttle })`: `dt` is real time (it drives the springs), `simDt` is the simulated time of the frame (the acceleration is the change of velocity divided by it; 0 when paused, so a pause or a reset never makes a fake acceleration). The acceleration is clamped to 12 g. `CameraRig.reset()` clears the swings (called on `R`, vehicle switch).
- Everything here is only for the screen: it never changes the physics.

## Precision mode (Phase 9)

- Holding `X` (`PRECISION_KEY` in `pilot.ts`) makes the sticks go only half way (`PRECISION_SCALE` = 0.5) for small, careful moves. It works in both modes and with a game controller: `FlightController` scales the sticks with `scaleSticks`, so the pilots do not know about it.
- Angle mode: the tilt goes to 15° instead of 30°, and the climb and the yaw are half too.
- Acro: the stick is half way, which with the cubic rate curve is much less than half of the turning speed (about 160 °/s instead of 700 °/s in the freestyle profile). The throttle lever also moves slowly (`PRECISION_THROTTLE` = 0.3 times its normal speed).
- The screen shows `Precision: on` and the OSD mode becomes `ACRO PRECISION` / `ANGLE PRECISION`. `X` does nothing alone. It is not Ctrl or Alt on purpose: the browser uses Ctrl+W, Ctrl+R and Alt+Left.

## FPV look, OSD, signal loss and game controller (Phase 9)

Inspired by a real FPV freestyle video: the view is the camera on the frame, with a wide lens, a slow shutter, a small OSD and a signal that breaks when the drone crashes.

- **Only the picture:** nothing in this section changes the physics.
- **Entering acro (`M`) switches to the FPV camera** (`Simulation.preferredCamera`, used by main). `C` still changes the camera.
- **Look (`src/render/fpvEffects.ts`):** `fpvLook(state, tilt, verticalFov, level, glitch, black)` is a pure function that returns the numbers for the picture: `distortion` (barrel lens), `pan` (blur up/down and sideways), `rollBlur` (blur around the center), `zoomBlur` (speed streaks), `vignette`, `aberration`, `glitch`, `black`. The blur is the turning speed of the camera (in the camera axes, so the tilt of the camera is taken into account) times `SHUTTER` (12 ms), divided by the field of view, and it has limits. `FpvPostProcess` draws the scene to a texture and then to the screen with a shader (12 taps along the movement). It is only used in the FPV view; with the effects `off` (and no signal loss) main draws the scene directly, as before. The same `K` key sets the level (off, subtle, normal, strong).
- **Signal loss (`src/render/signalLoss.ts`):** `SignalLoss` is only a clock: `lost` (1.4 s, noise and `CAM DISCONNECTED`), `reconnecting` (0.9 s, from black, `CAM CONNECTED`), `ok`. It starts when the vehicle hits the ground faster than `CRASH_SPEED` (6 m/s). The impact speed comes from `Simulation.takeImpact()` (the physics step sees it; a camera that guessed it from the change of velocity per frame would depend on the frame rate). A second crash within the cooldown is ignored.
- **OSD (`src/render/osd.ts`):** a small cross in the center and a line at the bottom (`osdText`: mode, speed in km/h, altitude, throttle, where the camera looks). `Simulation.notice` adds a short message (BACKFLIP, a refused flip). In the FPV view the text panel and the instruments are hidden by default; `H` shows or hides them, separately for the chase and the FPV views.
- **Game controller (`src/control/gamepad.ts`):** `sticksFromAxes` for the standard layout, mode 2 (left stick: throttle and yaw, right stick: pitch and roll), with a dead zone that grows from zero. Buttons call the keys that already exist (`BUTTON_KEYS`: A = `M`, Y = `G`, bumpers = flips, select = `C`, start = `R`). Main polls the controller each frame (`pollGamepad`); once a stick moves the controller is used (`Simulation.setAnalog(sticks)`), and pressing a flying key gives the control back to the keyboard. In angle mode the sticks are used as they are (no key smoothing); in acro the throttle stick is the lever itself, so the middle is the hover.

## Acro mode (Phase 9)

(This replaces the earlier "Acro mode and flips" section: there are no automatic flips any more. A flip is something the pilot does with the sticks.)

- The quad has two flight modes in `FlightController.mode`: `'angle'` (the sticks ask for a tilt, the drone levels itself) and `'acro'` (the sticks ask for a turning SPEED, the drone stays wherever it is left). Key `M` toggles. Going to acro in the air puts the throttle lever at the hover position; going back to angle mode levels the drone again and keeps its heading (`headingOf`, which also works with the nose straight up or down), which is the way to recover from a bad dive or an upside-down drone.
- **Rates** (`src/control/rates.ts`): per axis `rate = center * s + (max - center) * s^3`, with `s` the stick in -1..1. `center` is the sensitivity near the middle (fine moves), `max` is the rate at full stick. Profiles in `RATE_PROFILES`: smooth (350 °/s max), freestyle (700, default), race (900). Key `G` cycles. All rates are in rad/s inside the code, degrees only on the screen.
- **Rate loop only:** acro uses `AttitudeController.updateRate(omega, wantedRate, dt)`. Rates are around the BODY axes: x = roll, y = yaw, z = pitch, so a stick means the same thing whatever the attitude is (also upside down).
- **Sticks on a keyboard** (`AcroPilot`): a key moves the virtual stick away from the center slowly (2.5/s) and back quickly (6/s): a short tap is a small turn, holding it long enough is a full flip. The pilot decides when to let go.
- **Throttle is a lever** in acro: `W`/`S` move it and it stays; `Shift` is full throttle while held. Lever 0.5 = hover thrust exactly, the top is 85 % of the real maximum thrust (`acroThrust`). No tilt compensation, no altitude hold.
- **Air mode mixer** (`mixAirmode`): when the turn is too much for the motors, all motor thrusts are moved up or down together so the TURN stays right (the thrust changes instead). `mix()` is still used by angle mode and has not changed.
- The text panel in acro shows the throttle lever, the rates and **Camera aim**: where the FPV camera looks relative to the horizon (the camera is tilted up on the frame, so a pitch of -115° is "looking straight down").
- A nose pitched 90° down is NOT a dive: the thrust is horizontal then and the drone flies fast forward. To go down, pitch past the vertical (the thrust then points down) or just let it fall.

## Wind and gusts (Phase 9)
The wind is a world-frame air velocity (m/s). Everything aerodynamic uses the velocity relative to the air: velocity - wind. Ground speed (what the vehicle does over the ground) and airspeed (what the wings and the drag feel) are different numbers; the HUD shows both.
src/physics/wind.ts owns the model: WindSettings { name, speed, fromDeg, gust }, WIND_PRESETS (calm, light breeze, moderate wind, strong wind), windShear(height) and class Wind with at(time, height).
fromDeg is where the wind comes from, measured from the vehicle's start heading (+x). 0 = headwind, 90 = from the right. The mean wind vector is (-cos(from), 0, -sin(from)) * speed.
Gusts are a sum of 6 sines per axis (0.08-1.2 Hz, amplitude proportional to f^(-1/3)), normalised so the RMS equals gust; vertical gusts are half as strong. The phases come from a seeded PRNG (mulberry32), so the wind is a pure function of time and seed: same seed, same flight, and reset() replays the same gusts.
Height shear: (max(h, 1) / 10) ^ 0.2, clamped to [0.55, 1.6]. The wind speed in the settings is the one at 10 m.
Physics functions take an optional last argument wind (default NO_WIND), so old calls and tests keep working: stepQuad(..., dt, wind), stepVehicle(..., dt, wind), stepAirplane(plane, state, dt, controls, wind).
Simulations own a Wind, the current air vector and a time. setWind(wind) is part of the Simulation interface. step() advances time and samples the wind at the vehicle's height. reset() sets time back to 0.
The airplane assist needs the air-relative velocity for its stall protection (update(..., airVelocity)), not the ground velocity.
Key N cycles the presets (new seed each time). The presets are small on purpose: the trainer flies at about 12 m/s, so 7 m/s is already a strong wind for it.

## Camera effects (Phase 9)
src/render/cameraDynamics.ts holds the camera "feel". Cameras are still computed by targetPose in cameras.ts; the effects are extra arguments, so with no effects the poses are exactly the old ones.
FPV soft mount: the camera is a mass on a damped spring (Spring, x'' = w^2 (target - x) - 2 zeta w x') for pitch, roll and lift. The input is the acceleration of the vehicle in its body axes (x forward, y up, z right), in m/s2, without gravity (hovering or steady flight is 0). Forward acceleration tilts the view up, upward acceleration pushes the camera down, side acceleration leans the view the other way. The gains and frequencies are in MOUNT.
Vibration: a deterministic sum of sines of the time (vibration(time, channel)), multiplied by throttle^2. No random numbers, so the same flight looks the same.
Speed: the FPV field of view opens by up to fovPerSpeed degrees at fovFullSpeed m/s.
Chase camera: it follows the heading, plus chasePitchFollow and chaseRollFollow (in CameraConfig) of a smoothed pitch and roll of the vehicle (rate 7 1/s): nose up puts the camera lower behind it, banking banks the camera.
Levels: CameraEffects = off / subtle (0.5) / normal (1) / strong (1.8), key K. off is the old camera.
CameraRig.update(state, dt, { simDt, throttle }): dt is real time (it drives the springs), simDt is the simulated time of the frame (the acceleration is the change of velocity divided by it; 0 when paused, so a pause or a reset never makes a fake acceleration). The acceleration is clamped to 12 g. CameraRig.reset() clears the swings (called on R, vehicle switch).
Everything here is only for the screen: it never changes the physics.
The chase camera keeps up with fast vehicles: the smoothing is a first-order lag, and a lag alone falls behind a vehicle that moves at a constant speed (it was 31° off center in a 4 m/s climb). So the target gets a lead of velocity * dt / (exp(rate*dt) - 1), the exact distance a first-order lag trails behind a steady speed (it works for any frame rate). The camera is aimed at the real position of the vehicle (not at an orientation that was smoothed separately), and it is never farther than MAX_CHASE_STRETCH (6) chase distances. The camera never goes under chaseMinHeight. The fixed (tripod) camera does not move and always aims straight at the vehicle. Tests: tests/cameraFollow.test.ts (less than 1.5° off center at 5 to 60 m/s).

## Acro mode (Phase 9)

(This replaces the earlier "Acro mode and flips" section: there are no automatic flips any more. A flip is something the pilot does with the sticks.)

The quad has two flight modes in FlightController.mode: 'angle' (the sticks ask for a tilt, the drone levels itself) and 'acro' (the sticks ask for a turning SPEED, the drone stays wherever it is left). Key M toggles. Going to acro in the air puts the throttle lever at the hover position; going back to angle mode levels the drone again and keeps its heading (headingOf, which also works with the nose straight up or down), which is the way to recover from a bad dive or an upside-down drone.
Rates (src/control/rates.ts): per axis rate = center * s + (max - center) * s^3, with s the stick in -1..1. center is the sensitivity near the middle (fine moves), max is the rate at full stick. Profiles in RATE_PROFILES: smooth (350 °/s max), freestyle (700, default), race (900). Key G cycles. All rates are in rad/s inside the code, degrees only on the screen.
Rate loop only: acro uses AttitudeController.updateRate(omega, wantedRate, dt). Rates are around the BODY axes: x = roll, y = yaw, z = pitch, so a stick means the same thing whatever the attitude is (also upside down).
Sticks on a keyboard (AcroPilot): a key moves the virtual stick away from the center slowly (2.5/s) and back quickly (6/s): a short tap is a small turn, holding it long enough is a full flip. The pilot decides when to let go.
Throttle is a lever in acro: W/S move it and it stays; Shift is full throttle while held. Lever 0.5 = hover thrust exactly, the top is 85 % of the real maximum thrust (acroThrust). No tilt compensation, no altitude hold.
Air mode mixer (mixAirmode): when the turn is too much for the motors, all motor thrusts are moved up or down together so the TURN stays right (the thrust changes instead). mix() is still used by angle mode and has not changed.
The text panel in acro shows the throttle lever, the rates and Camera aim: where the FPV camera looks relative to the horizon (the camera is tilted up on the frame, so a pitch of -115° is "looking straight down").
A nose pitched 90° down is NOT a dive: the thrust is horizontal then and the drone flies fast forward. To go down, pitch past the vertical (the thrust then points down) or just let it fall.

## FPV look, OSD, signal loss and game controller (Phase 9)

Inspired by a real FPV freestyle video: the view is the camera on the frame, with a wide lens, a slow shutter, a small OSD and a signal that breaks when the drone crashes.

Only the picture: nothing in this section changes the physics.
Entering acro (M) switches to the FPV camera (Simulation.preferredCamera, used by main). C still changes the camera.
Look (src/render/fpvEffects.ts): fpvLook(state, tilt, verticalFov, level, glitch, black) is a pure function that returns the numbers for the picture: distortion (barrel lens), pan (blur up/down and sideways), rollBlur (blur around the center), zoomBlur (speed streaks), vignette, aberration, glitch, black. The blur is the turning speed of the camera (in the camera axes, so the tilt of the camera is taken into account) times SHUTTER (12 ms), divided by the field of view, and it has limits. FpvPostProcess draws the scene to a texture and then to the screen with a shader (12 taps along the movement). It is only used in the FPV view; with the effects off (and no signal loss) main draws the scene directly, as before. The same K key sets the level (off, subtle, normal, strong).
Signal loss (src/render/signalLoss.ts): SignalLoss is only a clock: lost (1.4 s, noise and CAM DISCONNECTED), reconnecting (0.9 s, from black, CAM CONNECTED), ok. It starts when the vehicle hits the ground faster than CRASH_SPEED (6 m/s). The impact speed comes from Simulation.takeImpact() (the physics step sees it; a camera that guessed it from the change of velocity per frame would depend on the frame rate). A second crash within the cooldown is ignored. The text is only shown in the FPV view.
A new drone after the crash: when the picture comes back (the moment lost turns into reconnecting, which SignalLoss.takeReconnect() tells once) main calls respawn(): sim.reset(), the recording and the camera swings are cleared. The black screen hides the change, and the pilot has a new, level drone at the start with the motors stopped. Without this the crashed drone stayed on the ground, tilted. respawn() does NOT reset the signal clock; resetSimulation() (key R) is respawn() plus signal.reset().
OSD (src/render/osd.ts): a small cross in the center and a line at the bottom (osdText: mode, speed in km/h, altitude, throttle, where the camera looks). If the vehicle has a battery, a second line above it (osdBatteryText). In the FPV view the text panel and the instruments are hidden by default; H shows or hides them, separately for the chase and the FPV views.
Game controller (src/control/gamepad.ts): sticksFromAxes for the standard layout, mode 2 (left stick: throttle and yaw, right stick: pitch and roll), with a dead zone that grows from zero. Buttons call the keys that already exist (BUTTON_KEYS: A = M, Y = G, select = C, start = R). Main polls the controller each frame (pollGamepad); once a stick moves the controller is used (Simulation.setAnalog(sticks)), and pressing a flying key gives the control back to the keyboard. In angle mode the sticks are used as they are (no key smoothing); in acro the throttle stick is the lever itself, so the middle is the hover.

## Precision mode (Phase 9)
Holding X (PRECISION_KEY in pilot.ts) makes the sticks go only half way (PRECISION_SCALE = 0.5) for small, careful moves. It works in both modes and with a game controller: FlightController scales the sticks with scaleSticks, so the pilots do not know about it.
Angle mode: the tilt goes to 15° instead of 30°, and the climb and the yaw are half too.
Acro: the stick is half way, which with the cubic rate curve is much less than half of the turning speed (about 160 °/s instead of 700 °/s in the freestyle profile). The throttle lever also moves slowly (PRECISION_THROTTLE = 0.3 times its normal speed).
The screen shows Precision: on and the OSD mode becomes ACRO PRECISION / ANGLE PRECISION. X does nothing alone. It is not Ctrl or Alt on purpose: the browser uses Ctrl+W, Ctrl+R and Alt+Left.

## Ground effect (Phase 9)
Close to the ground a propeller pushes more with the same power. src/physics/groundEffect.ts: groundEffectFactor(height, radius, facing, airspeed) = 1 / (1 - (R / 4z)^2) (Cheeseman and Bennett), where z is the height of the propeller disk above the ground. With the 5 inch propellers (DEFAULT_PROPELLER_RADIUS 63.5 mm) a quad on its landing gear gains 7 to 9 % thrust, 2 % at two radii, nothing worth measuring above half a meter. z is never smaller than 0.6 R (the formula blows up near R/4).
rotorGroundGains(params, position, orientation, velocity, wind) gives the factor of each of the four propellers: each has its own height, so a tilted quad has more thrust on the side that is closer to the ground. The effect fades with the horizontal speed through the air (half gone at GROUND_EFFECT_FADE_SPEED = 3 m/s, an approximation), and is zero for a propeller that does not push toward the ground (sideways or upside down).
thrustAndTorque(params, speeds, gains?) multiplies the thrust of each motor by its gain (default 1). The reaction torque around the vertical axis is not changed. stepQuad computes the gains from the state, so the effect is always on. QuadParams.groundEffect = false turns it off and propellerRadius sets the radius. The physics tests that start at y = 0 (free space: drag, quadcopter, vehicle) use groundEffect: false.
Angle mode compensates it: a centered stick means "hold the altitude", so FlightController.updateAngle divides the thrust by the average gain. Without it a quad sitting on the ground would float up by itself. Acro does not: the lever is the exact thrust and the pilot feels the effect.
The text panel shows Ground effect: +N% thrust when it is 0.5 % or more.

## Flight stats and the battery (Phase 9)
src/telemetry/flightStats.ts: FlightStats (air time above AIRBORNE_ALTITUDE 0.15 m, distance, top speed, max altitude, max thrust in g, peak current, lowest cell voltage); formatTime(s) = m:ss. QuadSimulation updates it at each physics step and clears it in reset(). The panel shows the Thrust (g = total motor thrust / weight, 1 at a hover) and Flight lines. Simulation has the optional batteryNow, thrustG and flightStats.
CSV: the recording has 5 more columns, voltage_v,current_a,drawn_mah,charge_pct,thrust_g; they are empty for a vehicle without a battery. TelemetryRecorder.record(time, data, extra?). The HUD draws the voltage and current graphs only when the samples have them.
The battery model (src/physics/battery.ts) is OFF: BATTERY_ENABLED = false, because with the current motor (full throttle: 7.8 g, 2.6 kW) a 4S 1300 mAh pack is empty in 25 s of full throttle (hover: about 9 minutes). Change the constant to true to turn it on (QuadSimulation.batteryEnabled is the switch the tests use). Before that, the pack or the motor power should change (a bigger pack, or a more realistic motor).
How it works when it is on: LiPo curve per cell (cellVoltageAtCharge), terminal voltage V = OCV - I·R, current from the power P = V·I (I = (OCV - sqrt(OCV² - 4RP)) / 2R), the power of the motors is the propellers' kQ·w³ divided by the efficiency (0.85) plus 5 W of electronics. Battery.speedLimit(fullPower) is the fraction of the maximum motor speed the pack still allows (power goes with speed³); the flight controller does not know about it (the motors follow the asked speed below the limit, like the voltage compensation of a real controller). Below 5 % charge the limit falls to 15 %: the quad falls. low (3.5 V/cell at rest) and critical (3.3 V/cell) drive the OSD warning. reset() gives a new full pack.

## ## The city and collision with the world (Phase 9)

- **The world is made of boxes that line up with the axes** (`src/world/boxes.ts`: `Box`, `box`, `boxAt`, `collider`). The same boxes are drawn and hit: what you see is what you crash into. A `Collider` is a group of boxes (one building, one tree, one car) with a box around all of them, so a thing that is far away costs one check.
- **Collision (`src/world/collision.ts`):** `applyWorld(state, world, dt)` is a pure function. The drone is a short upright cylinder (`DRONE_RADIUS` 0.18 m, `DRONE_HALF_HEIGHT` 0.03 m, the same as `GROUND_CLEARANCE`, so it rests on a roof like on the ground): against a box that is the box grown by those sizes, and the drone is a point. If the point is inside, it goes out through the face with the least depth (the physics steps are far smaller than a wall: 8 cm at 40 m/s), the speed into the face is removed (10 % bounce) and the speed along it is rubbed away like on the ground (0.15 s). It returns the new state and `impact`: the speed that hit the surface, the same kind of number as the ground impact. The input state is never changed.
- `QuadSimulation.setWorld(world)` (optional `Simulation.setWorld?`): in `step()` the order is physics, then `applyWorld`, then `applyGround`. A hit on a wall counts in `takeImpact()` like a hit on the ground, so a crash at more than `CRASH_SPEED` loses the video and a new drone appears at the start. Without a world (the tests, the airplane) only the ground is there. A drone made in the editor gets the same world (main sets it in `onFly`).
- **The city (`src/world/city.ts`):** `createCity(seed = 7)` is a pure function of the seed (mulberry32): same seed, same city. Streets 12 m wide every 40 m (`STREET_PERIOD`), blocks of 28 m with a 2 m sidewalk, 6 x 6 blocks, `CITY_EXTENT` 126 m. The drone starts in the middle of a crossing (0, 0) looking down a street along +x; nothing solid is within 6 m of it and there are no cars within `START_CLEAR` (14 m). The block to the left of the start is always a building you can enter and the one to the right always a park.
- **Block types:** `shell` (a building you can fly into), `tower` (solid, 6 to 13 floors), `mixed` (2 to 4 solid buildings with alleys between), `park` (trees, bushes, hedge, benches) and `parking` (cars). A **shell** has 3 or 4 floors of `FLOOR_HEIGHT` 3.2 m, walls of 0.3 m with windows (`WINDOW`: 1.8 x 1.6 m, sill 0.9 m, every 3.2 m) and a door in the middle of each long wall on the ground floor (`DOOR` 2.4 x 2.5 m), floors of 0.25 m with a hole for the stairs, stairs (steps of 0.2 x 0.27 m, a straight flight from floor to floor), and a roof with a low wall. The windows of the towers are painted on (not solid, no hole).
- **Built from small pieces:** `wallOfFloor` makes a wall as pillars between the openings and a strip under and over each opening. `windowCenters(length)` says where the windows are, so the tests and the generator agree. Trees are a trunk and a box in the middle of the crown that is smaller than the drawn crown (leaves are light); bushes, cars (body and cabin) and lamps are boxes too.
- **Drawing (`src/render/cityModel.ts`):** all the boxes go into ONE mesh (`boxMeshData` is pure and gives positions, normals, colors and indices; the color is in the vertices, with a small change of brightness per piece, no random numbers), and the round crowns and bushes are two instanced meshes (ball and cone). A piece with `solid: false` is only drawn (streets, sidewalks, grass, painted windows). Main shows the city only for the quad; the old posts and the runway are for the airplane (the posts are hidden for the quad, not removed).
- **The sky:** `applySky(city)` in main: daylight sky and fog, a soft ambient light (the rooms of the shells would be black without it) and no grid for the city; the old dark sky and the grid for the airplane. The grid under the streets flickered through them.
- The airplane does not collide with the city yet (it has no `setWorld`).

## FPV camera like the reference videos (Phase 9)

Made after two videos of a bodycam FPV game (goggles OSD with FOV:130° TILT:45°, a strong wide lens, parts of the drone at the edges of the picture, the sticks drawn at the bottom).

Field of view: unchanged. QUAD_CAMERAS.fpvFov 105° is the vertical one; at 16:9 that is about 133° across, the same as the reference (130°). The OSD shows the horizontal one (computed in main from the pose and camera.aspect).
Tilt of the camera: [.] tilts it up and [,] down, 5° each, from 0° to 60° (QuadSimulation.tiltCamera). The reference uses 45° for freestyle; our default stays 25°. Every QuadSimulation has its OWN copy of the camera config ({ ...QUAD_CAMERAS }), so changing the tilt never changes the shared default (a test checks it). The OSD has two lines at the left, FOV:133° and TILT:25° (osdCameraText), only for the quad.
Lens (src/render/fpvEffects.ts): a new field FpvLook.softness (0.0028 at the normal level, 0 when the effects are off). In the shader every tap also moves on a small circle (golden angle) by softness * r^4, with r the distance to the center of the picture: the middle stays sharp, the edges are soft, like a cheap wide lens. Aberration went from 0.006 to 0.009. These are picture effects only; the physics is not touched.
The drone in its own picture: createQuadModel now also returns fpvParts, the set of the parts of the two FRONT arms (arm, motor, propeller and a green LED strip, which is new). showFpvParts(model, fpv) hides everything else when the FPV view is on. Simulation.setFpvView?(on): main calls it every frame and hides the whole model only for vehicles without it (the airplane). With the tilt at 25° or more the front propellers show at the two lower corners of the picture.
The sticks on the OSD: FlightController.shownSticks (angle mode: the smoothed pilot sticks; acro: the sticks plus the mouse, the throttle is the lever 2 * level - 1, full with Shift or the left button). QuadSimulation.stickDisplay turns them into what a radio shows (StickDisplay, each -1..1, x right, y UP): left stick = yaw (x) and throttle (y), right stick = roll (x) and pitch (y; forward = nose down = up on the screen). Osd draws two boxes with a dot at the bottom, in the FPV view.
Not done on purpose: the burnt-out white sky and the bloom of the reference (it would change the look of the city a lot), and the link-quality bars and the pack voltage (we have no real link or battery behind them; the battery is off).
The mouse on the sticks: in acro the mouse asks for a turning SPEED, and the picture needs a stick position: rateToStick(axis, rate) (in rates.ts) is the inverse of stickToRate (bisection), so 100 °/s of mouse looks like a stick moved a lot, not a hair. The horizontal mouse is the yaw (left stick, like on a radio) and the vertical mouse is the pitch (right stick, up); there is no roll on the mouse. In angle mode the right stick moves with the mouse only while the left button is held (that is when the drone flies).

Tests: tests/fpvReference.test.ts (tilt keys and limits, own copy of the camera, OSD text, stick display in both modes and with the mouse, FPV parts, softness levels).

## ## FPV camera like the reference videos (Phase 9)

Made after two videos of a bodycam FPV game (goggles OSD with `FOV:130° TILT:45°`, a strong wide lens, parts of the drone at the edges of the picture, the sticks drawn at the bottom).

- **Field of view:** unchanged. `QUAD_CAMERAS.fpvFov` 105° is the vertical one; at 16:9 that is about 133° across, the same as the reference (130°). The OSD shows the horizontal one (computed in main from the pose and `camera.aspect`).
- **Tilt of the camera:** `[.]` tilts it up and `[,]` down, 5° each, from 0° to 60° (`QuadSimulation.tiltCamera`). The reference uses 45° for freestyle; our default stays 25°. Every `QuadSimulation` has its OWN copy of the camera config (`{ ...QUAD_CAMERAS }`), so changing the tilt never changes the shared default (a test checks it). The OSD has two lines at the left, `FOV:133°` and `TILT:25°` (`osdCameraText`), only for the quad.
- **Lens (`src/render/fpvEffects.ts`):** a new field `FpvLook.softness` (0.0028 at the normal level, 0 when the effects are off). In the shader every tap also moves on a small circle (golden angle) by `softness * r^4`, with r the distance to the center of the picture: the middle stays sharp, the edges are soft, like a cheap wide lens. Aberration went from 0.006 to 0.009. These are picture effects only; the physics is not touched.
- **The drone in its own picture:** `createQuadModel` now also returns `fpvParts`, the set of the parts of the two FRONT arms (arm, motor, propeller and a green LED strip, which is new). `showFpvParts(model, fpv)` hides everything else when the FPV view is on. `Simulation.setFpvView?(on)`: main calls it every frame and hides the whole model only for vehicles without it (the airplane). With the tilt at 25° or more the front propellers show at the two lower corners of the picture.
- **The sticks on the OSD:** `FlightController.shownSticks` (angle mode: the smoothed pilot sticks; acro: the sticks plus the mouse, the throttle is the lever `2 * level - 1`, full with Shift or the left button). `QuadSimulation.stickDisplay` turns them into what a radio shows (`StickDisplay`, each -1..1, x right, y UP): left stick = yaw (x) and throttle (y), right stick = roll (x) and pitch (y; forward = nose down = up on the screen). `Osd` draws two boxes with a dot at the bottom, in the FPV view.
- **Not done on purpose:** the burnt-out white sky and the bloom of the reference (it would change the look of the city a lot), and the link-quality bars and the pack voltage (we have no real link or battery behind them; the battery is off).

- **The mouse on the sticks:** in acro the mouse asks for a turning SPEED, and the picture needs a stick position: `rateToStick(axis, rate)` (in `rates.ts`) is the inverse of `stickToRate` (bisection), so 100 °/s of mouse looks like a stick moved a lot, not a hair. The horizontal mouse is the yaw (left stick, like on a radio) and the vertical mouse is the pitch (right stick, up); the mouse itself has no roll axis, but in acro it banks the drone into the turn (next point). In angle mode the right stick moves with the mouse only while the left button is held (that is when the drone flies).
- **Banking into the turn (acro with the mouse):** while the mouse turns the drone, the drone also banks into the turn, so the right stick moves sideways too. The target bank is `-BANK_PER_YAW_RATE * omega.y` (0.1 rad per rad/s, at most `MAX_BANK` 0.45 rad), the roll rate that goes to it is `(target - bank) / BANK_TIME` (0.15 s), and the bank is measured from the horizon (`-asin(right.y)`, `right` = the body +z axis in the world). It stays on for `BANK_HOLD` 1.5 s after the last mouse turn (so the drone levels again when the turn is over) and is off while the arrow keys roll (`acro.roll !== 0`) or the top of the drone is tilted more than 60° (`BANK_ACTIVE_UP` 0.5), so it never fights a flip. Measured: a 30° mouse turn banks 15°, a 90° turn 19°, and 2 s after the turn the bank is back to 0.4°. The yaw is not changed: a 60° mouse turn is still about 60°. (A first try that integrated the commanded roll did NOT level again: after a yaw of 90° the body x axis is not where it was, so undoing the same roll angle left 14° of tilt. That is why the bank is measured from the horizon.)

Tests: `tests/fpvReference.test.ts` (tilt keys and limits, own copy of the camera, OSD text, stick display in both modes and with the mouse, FPV parts, softness levels).