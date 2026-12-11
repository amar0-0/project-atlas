# Level 1 Engineering Answers

## 1. Language & Routing Approach

I used Python 3.11 with the supplied zero-dependency `AtlasClient`. The controller reads the target object, destination, workspace, and obstacle list at runtime, then creates top-down approach, transfer, and release targets. It keeps several analytical IK branches per waypoint and accepts a route only after every joint-space segment is swept-collision checked; route candidates include direct overhead transfers plus corridors derived from expanded live obstacle bounds.

## 2. Physical Limits & Swept Collisions

Swept collision checking was the most important rule. A safe-looking TCP line is insufficient because the simulator checks every arm link and, after grasping, the carried module; the planner therefore checks the same full joint segments before asking the robot to execute them. It also uses top-down poses for the 32 mm XY / 28 mm Z grasp envelope and releases at the destination object-centre height, avoiding an unsafe drop.

## 3. Fault & Uncertainty Recovery

After every `close_gripper()` call, the controller calls `inspect_gripper()` and verifies that it holds `EM-01`. On `GRIPPER_SLIP_FAULT`, it opens the empty gripper, re-reads the measured object pose, re-aligns without adding an arbitrary XY bias, and retries a bounded number of times. In the public `soak_test_fault` run at seed 77, the first grip slipped and the recovery passed with a 2.05 mm final XY placement error, inside the 25 mm tolerance.

## 4. Custom Scenario & Verification

I added `candidate/experiments/dual_obstacle_detour.json`, which shifts both stations and combines a tall, non-overflyable offset cylinder with a low baffle. It passed at seed 42 using a four-waypoint side route. A very narrow layout that leaves no kinematically reachable side corridor could still defeat this finite candidate-route planner; I verified the custom scenario through the actual simulator report and confirmed zero collisions and zero constraint violations rather than trusting the route geometry alone.
