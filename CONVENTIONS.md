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
- A centered throttle stick means HOVER (thrust = weight). Full stick = ±50 % of the weight. Altitude assist: thrust is divided by cos(tilt), limited to 2x the weight.
- Air drag: F = −(c1 + c2·|v|)·v. The base racing quad has no drag (so the physics tests stay exact); withAirDrag() adds c1 = 0.6 N·s/m and c2 = 0.02 N·s²/m² for flying.
- Ground: the body center rests at 0.03 m. The quad cannot go below it, vertical speed is zeroed and horizontal speed dies out with a 0.15 s time constant.
- Units for display only: 1 kg = 2.20462 lb, 1 m = 3.28084 ft, 1 m/s = 3.6 km/h = 2.23694 mph.
- Code: src/control/pilot.ts, src/control/flightController.ts, src/physics/ground.ts, src/units.ts, src/render/quadModel.ts, src/main.ts.npm test -- --run

## Cameras, HUD and telemetry

- Cameras live in `src/render/cameras.ts`. Each mode (chase, fpv, fixed) has a target pose computed from the quad state; `CameraRig` smooths the movement. The FPV camera is rigid (no smoothing).
- Flight data (altitude, speed, roll, pitch, heading) is computed in ONE place: `src/telemetry/flightData.ts`, always in SI units and radians. Conversions happen only when drawing.
- Roll is positive with the right side down. Pitch is positive with the nose up. Heading is positive when turning left, seen from above.
- Telemetry is recorded at 20 Hz (not at every physics step) and keeps the last 60 s. CSV angles are in degrees.
- The HUD is drawing only: it must never change the simulation.