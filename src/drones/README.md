# Drone files

Each `.json` file in this folder is one drone. Edit the file and the drone changes: no code to touch.
The loader (`schema.ts`) checks the file and lists every problem it finds, with the place of each one.

## Rules

- Positions are `[x, y, z]` = `[forward, up, right]`, in meters, in the *design frame* (the origin can be anywhere; the physics measures everything from the center of mass).
- Every number has its unit in the name: `positionM`, `sizeM`, `areaM2`, `spanM`, `staticThrustN`, `zeroThrustSpeedMs`, `incidenceDeg`, `dihedralDeg`, `effectDeg`.
- The mass of a part is `{ "kg": 0.11 }` **or** `{ "lb": 0.24 }` (exactly one of them). Everything is converted to kg when the file is read.
- Unknown fields are errors (so a typo like `"masss"` does not silently disappear).

## Fields

Both types: `formatVersion` (1), `type` (`"quad"` or `"airplane"`), `name`, `parts`.

A part: `name`, `mass`, `positionM`, `sizeM` (a box around the part, used for its inertia), and an optional `tag` (a unique name the editor and the physics use to find the part: `motor1`..`motor4`, `wing`, `tail`, `fin`, `motor`, `battery`).

**Quad** (`type: "quad"`)
- 4 parts with the tags `motor1` (front left), `motor2` (front right), `motor3` (back right), `motor4` (back left).
- `motors`: `thrustCoeff` (N per (rad/s)²) and `torqueCoeff` (N·m per (rad/s)²).
- `airDrag`: `linear` (N per m/s) and `quadratic` (N per (m/s)²).

**Airplane** (`type: "airplane"`)
- `surfaces`: a list of `name`, `orientation` (`"horizontal"` or `"vertical"`), `positionM`, `areaM2`, `spanM`, `aspectRatio` (of the whole wing), `incidenceDeg`, `dihedralDeg` (optional, horizontal surfaces on one side only), and an optional `control` = `{ "channel": "elevator" | "aileron" | "rudder", "effectDeg": number }`.
- `attachedTo` (optional, on a surface or on `propulsion`): the tag of the part it is fixed to. The editor moves it together with that part (move the `wing` part and both wing halves follow). The tag must exist.
- `fuselageDragAreaM2`.
- `propulsion`: `positionM`, `staticThrustN`, `zeroThrustSpeedMs`, optional `attachedTo`.

## Adding a drone

1. Copy a file and change it.
2. Import it in `library.ts` and add a `load...` function.
