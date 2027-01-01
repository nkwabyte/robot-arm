# Late "move done" messages

`serial_link.drive` used to wait 1 s longer than the commanded time, by the computer's clock. If the answer came later, the drive counted as a timeout and the believed position stayed where it was, although the robot had moved. Three missions of round 6 (29, 31, 33) failed this way.

**Now** the board says when a move is over. The link waits as long as the board's status says "moving". If the end message is lost, the status tells that the wheels stand still and why, and the board's clock how long they ran. End messages of earlier moves are ignored. A move cut short, or one whose board went silent, is counted as far as it is known to have run.

**Simulation test** (`missions.json`). The simulator was paused 0.3 s out of every 0.4 s in bursts of 20 s, every 50 s, so it ran at about a quarter of its speed in those bursts.

- Before the fix: 29, 31 and 33 all failed.
- After the fix: 5 of 5 slowed missions passed (29, 31, 33, 40 and numbered 7). The move ends came over 1 s late 59 times, by up to 5.6 s.
- One more run of 29 after the fix was not slowed, because the slowing script had stopped; it is marked `slowed: false` and is not counted.

Lost messages were tested only against a stand-in board (`tests/test_late_move.py`), not in missions and not on the real robot.

These are development runs (`*_dev_late_*`): never pool them with the rounds.
