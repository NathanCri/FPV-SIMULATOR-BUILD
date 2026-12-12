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