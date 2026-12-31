# Repeated pick tests behind the cap-contact fix (Webots simulation, 30 Dec 2026)
Made with `tools/paper/cap_contact_test.py`, three simulators (files `_0`, `_1`, `_2`).

Pick, carry and reverse 25 cm (`events` lists contacts; `*_contacts_*` is the raw jaw/vial log):

| Files | Arm code | Lifts | Cap touched |
|---|---|---|---|
| `before_*` | original | 31 | 2 |
| `gentle_swing_only_*` | arm steps of at most 1 deg while holding | 90 | 1 |
| `both_fixes_*` | the same, and jaws closing in 0.5 deg steps | 105 | 0 |

Closing the jaws only, arm still (`rise_mm` over 0.3 = the vial crept up):

| Files | Jaw closing | Closes | Crept up |
|---|---|---|---|
| `close_only_1_0` | original speed | 52 | 5 |
| `close_only_1_2` | original speed, simulated jaws linked (experiment, removed) | 52 | 6 |
| `close_only_1_1`, `close_only_2_0`, `close_only_2_1` | 0.5 deg steps (used) | 151 | 0 |
| `close_only_2_2` | 1.0 deg steps | 74 | 1 |

In one of the 105 lifts the vial crept up about 2 mm while the jaws closed, without contact.
The 91 missions were then repeated: `sim_gentle/`, `sim_numbered_gentle/`, `sim_corridor_gentle/` (before: `sim/`, `sim_numbered/`, `sim_corridor_v3/`).
