# Telling the spots apart by their printed numbers (Webots, 2026-12-31 and 2027-01-01)

**First version** (round 7): no limit on distance or on the size of a correction. **Final version** (round 8): one number alone counts up to 50 cm from the spots, two or more up to 64 cm, corrections over 15 cm are refused.

- `pictures.json`: 1,875 front-camera pictures in five sets (A-E; true pose recorded with each). `true`: the spots in view; `read_first_version`, `read`: what each version reads; `result...`: right / not read / no dot in view / WRONG by so many cm.
  - First version: 1,074 right, 15 wrong (2 by 10 cm, 13 by 40-80 cm), none of them in set A. Final: 1,011 right, 6 wrong, all by 40 cm or more, which the 15 cm limit refuses.
  - Sets A and C were fresh when taken. The final rule was chosen on all five, so they are **not** an independent test of it; round 8 is.
- `missions.json`: moved-back missions in which the robot's believed position was pushed 8 to 10 cm sideways on the way to the plate.
  - First version: 9 of 9 on the right spot (5 home; 9 home in a repeat with `rod_fix`).
  - 50 cm limit only: 7 of 9; 2 stopped with the vial in the gripper, because the robot noticed too late that it was off course.
  - Final version: 8 of 9 on the right spot, 7 of them home; 1 stopped while still among the desk vials, before any number was in view.
  - Without reading (`off`): 2 of 3 on the neighbouring spot, 1 stopped on the way.
  - `pushed` null: round 7 missions 17, 331 and 336 repeated with the final version; all three right and home.
- Tests, never to be pooled with the mission results.
