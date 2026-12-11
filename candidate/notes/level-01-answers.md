# Level 1 Answers

1. **Language and routing.** JavaScript. The controller runs A* over a cylindrical grid of tool-down waypoints around the base, and tests each edge with `solveIK` and the swept `checkCollision`, so no obstacle coordinates are hardcoded. It executes the same joint-space motions it checked, and uses short straight-line moves only for vertical approach and retreat.

2. **Most important physical rule.** Swept link and carried-box collision. The transfer is planned after the grasp so the held box is part of every check, with a 12 mm safety margin in transit.

3. **Faults and uncertainty.** `closeGripper` returns `GRIPPER_SLIP_FAULT` on a slip; the controller opens the gripper, retreats, re-reads the module pose and retries (up to 4 attempts), and confirms the hold with `inspectGripper`. Sensor noise is reduced by averaging 25 pose readings, with no added offset.

4. **Custom scenario and verification.** `custom_dual_posts.json` adds a 0.60 m post and a 0.32 m wall between the stations. The planner could still fail on a very narrow gap that falls between grid waypoints, or a layout that needs the gripper yaw to change mid-route. What I verified myself: The controller is picking up the things without crashing with any obstacle and all of the scenarios are being passsed.

