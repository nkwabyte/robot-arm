# Round 9 (`sim_clock`, `sim_numbered_clock`, `sim_corridor_clock`), 1 Jan 2027

The board now says when a move is over (`late_moves/README.md`). Code hashes were the same before and after the run. 134 of 136 passed: free 29 of 30, numbered 15 of 16, moved back 45 of 45 from the old starts (16-60) and 45 of 45 from new starts (408-452). Of the 91 repeated missions 89 passed (round 8: 90).

**The fix in use.** In 447, 449 and 451 one "move done" each came 1.0 to 1.2 s late, when the computer was busy (load 13 to 16 on 12 cores). The old code would have lost count of these moves. All three missions passed. None of the 1,213 position corrections (moved-back missions) left the robot more than 5 cm off.

| Mission | What happened | Cause |
|---|---|---|
| free, perturbed 5 | Delivered and back home, but the robot touched the cap of the vial it was holding, 72 mm up, at 19.1 s | Same kind of contact as in round 1; the first in rounds 2 to 9. Cause not found. No late move in this mission |
| numbered 15 | Stopped and asked, holding vial 4: "cannot get round the vials" | It drove up the side lane twice and turned back before the plate. The map is not recorded in this layout, so the cause is not known; numbered 7 in round 6 stopped in a similar way |

434 passed but stopped 92 cm short of the start.

Each of the two failed missions was repeated three times (`*_dev_rep9_*`, not counted).

All six repeats passed, without contact. So neither failure is tied to its start, and both can come back.
