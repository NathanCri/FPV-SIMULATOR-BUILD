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