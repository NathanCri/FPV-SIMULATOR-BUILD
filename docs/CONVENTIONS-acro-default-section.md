## Acro as an option, angle as the start (Phase 9)

- `QuadSimulation.acroByDefault` (static, false by default, and `main.ts` leaves it false): when true a new drone starts in acro mode.
- The council asked for angle mode at the start (the drone levels itself) and acro one key away: `[1]` acro, `[2]` angle, `[3]` horizon, `[4]` position hold, `[M]` next mode.
- A reset (`[R]`, a crash) keeps the mode the pilot chose.
- The airplane has its own controls and is not changed.
- Test: `tests/acroDefault.test.ts`.
