# Vial lying across a front-row spot (Webots, 2026-12-31)

- `pictures.json`: one row per picture. `before` / `now`: the spot check without and with the bare-plate check (`unseen`: the spot's mark is hidden, so the robot never places there). `plate_bare`: true / false / null (cannot tell). `gap_cm`: distance between the lying vial and the place where the next one would stand; negative = overlap.
  Quote only the fresh set as the test. The settings were chosen on the other random set.
- `missions.json`: 9 missions with a vial lying on the asked spot (`check_on` true) and 3 of the same with the check switched off. The scripted operator either cleared the spot or chose the suggested one. An earlier try is not included: the lying vials rolled away by themselves before the robot came (no rolling resistance in the simulator), so vials laid down were held still unless pushed.
- The full mission records are in `../sim_corridor_dev_lie`, `../sim_corridor_dev_lie_old` and `../sim_numbered_dev_lie` (tests, never to be pooled with the mission results).
