# Round 6 (tag `_bare`, Webots, 2026-12-31): the six failures of 136 missions

Code hashes were the same before and after the run. The new bare-plate check was involved in none of the six: it raised no question in any of the 136 missions, and the robot never had to back up to look.

| Mission | What happened | Cause |
|---|---|---|
| moved back 22 | Vial 2, asked for 706, stands at 705; the robot reported the delivery as complete, then ended away from the start | Its believed position was 9.3 cm off sideways at the plate (all other missions: at most 0.8 cm). The spots are 10 cm apart and look alike, so it lined up with the neighbour. The error built up on the drive up the side lane |
| moved back 29 | Delivered correctly; edge sensor stopped it on the way home | Uncounted movement (below): turned 69 deg, believed 0 |
| moved back 31 | Paused holding vial 3 | Uncounted movement: drove 21 and 14 cm, believed 0 |
| moved back 33 | Paused before picking anything | Uncounted movement: turned 61 deg, believed 4 |
| moved back 312 | Could not pick vial 4: too close to it after a failed first try, every further move refused | Not traced further |
| numbered 7 | Stopped and asked, holding vial 2: "vials stand in the way" of 713 | From its map, before the drive to the plate; the way was open in the other rounds |

**Uncounted movements.** `serial_link.drive` waits 1 s longer than the commanded time (computer clock) for "move done". If the simulator runs slower than real time, the answer comes too late, the drive counts as a timeout, and `controller.drive` leaves the believed position unchanged although the robot moved. This hit 29, 31 and 33 within the same half minute (about 20:18), in all three simulators running side by side, and once in 293, which still passed. In the 270 moved-back missions of rounds 3 to 5 it never happened. It points to a short overload of the computer, but nothing recorded the load at that moment. The same would happen on the real robot if a "move done" message were lost.

**Repeats.** Each of the six was run once more afterwards (`sim_corridor_dev_repeat`, `sim_numbered_dev_repeat`); all six passed. They only show that the failures do not come back every time. They are not counted anywhere.
