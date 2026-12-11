# Level 2 Answers

1. **Black box design.** `candidate/black-box/handover.json` plus `lookup.js`. JSON keeps verified facts, false or outdated claims, citations and next actions separate, can be pasted into a fresh chat as is, and can be searched from the terminal with no dependencies.

2. **Contradictions caught.** "Maximum speedScale is 0.80" (REC-02) is false: the robot model allows 1.0, and all six scenarios run at 1.0. "The grasp failure was an IK error" (shift beta note) is false: REC-06 shows dXY 9.4 mm against a 32 mm limit and a `GRIPPER_SLIP_FAULT` that a retry cleared.

3. **Optimization hypothesis and result.** The bottleneck was low speed (0.8 transit, 0.4 straight moves) and routing by distance instead of time. I raised speed to 1.0, made A\* minimise estimated move time, removed redundant waypoints and cut hover height from 0.14 to 0.12 m. Over 6 scenarios x 2 runs: sim time 8.85 -> 5.90 s (33.3% faster), joint movement 9.64 -> 9.30 rad, path 1.96 -> 1.91 m, commands 10.5 -> 10.17, 12/12 passes, 0 collisions.

4. **Trade-offs and continuity.** Transit safety margin went from 12 mm to 10 mm, hover is 20 mm lower, and full speed would leave less room for error on real hardware. Fresh-chat test: using only handover.json, a new chat correctly gave 1.0 as the speed limit and identified GRIPPER_SLIP_FAULT as the grasp failure rather than IK inaccuracy. However, it did not list all three next actions, so the fresh-chat test was only partially successful.
