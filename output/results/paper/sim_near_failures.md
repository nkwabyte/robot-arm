# Rounds 7 and 8 (Webots, 2027-01-01)

Code hashes were the same before and after each run. Both rounds: the 91 missions of the earlier rounds from the same starts, and 45 moved-back missions from new ones.

## Round 7 (tag `_read`): 136 of 136 pass, but not clean
First version of reading the printed spot numbers. In three moved-back missions the robot misread them about 60 cm from the spots, backing away after the delivery, and moved its believed position: 17 by 10 cm, 331 by 10 cm, 336 by 60 cm (put right later). 17 and 331 stopped 97 and 114 cm short of the start. They pass by the rule used in every round (one vial upright at the right place, mission reported complete, nothing touched or pushed), which does not ask for the full way back. 3 of 1,216 position corrections left the robot more than 5 cm off. Starts 318-362 served to find this flaw.

## Round 8 (tag `_near`): 135 of 136 pass; the round to report
One number alone counts only within 50 cm of the spots, two or more up to 64 cm, and a correction of more than 15 cm is refused (`spot_numbers/README.md`). None of 1,177 corrections left the robot more than 5 cm off. No contact, no pushed vial, no wrong vial, no wrong spot, no question asked. New starts 363-407 (never used before): 45 of 45.

| Mission | What happened | Cause |
|---|---|---|
| moved back 23, failed | Gave up: vial 3 "not among those it can read" | It read the label as 3 six times out of six in one look, and could not read it in the closer looks. A label read from one distance only is not trusted |
| moved back 37, passes | Delivered to the right spot, then stopped 115 cm short of the start | Vials of the desk were on its map a few cm nearer than they stood; it backed up to one and would not pass. Its own position was right (0.4 cm) |

Uncounted movements (three failures in round 6) did not recur in rounds 7 and 8. Their cause has not been fixed.

Missions that stopped far from the start but pass, in the other rounds (moved back): 60 in round 2, 120 in round 3.
