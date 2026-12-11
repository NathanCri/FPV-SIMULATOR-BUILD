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