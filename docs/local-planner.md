# Static obstacle planning with a braking clearance preference

Issue #23 implements an offline-testable local planner in the ROS `navigator` library. The planner reads a vehicle position and velocity, a mission target, and a timestamped snapshot of static obstacle points. It returns a short, time-parameterized maneuver or a stop result. Issue #24 connects it to the FSM for simulated search and return flight.

## Why this algorithm

A route around an obstacle answers only where the vehicle should go. The local planner also needs to answer whether the vehicle can change velocity, make useful progress, and stop with clearance from the obstacles it observed. A finite set of constant-acceleration maneuvers makes those checks explicit. Each candidate has the same three phases: steer to a requested horizontal velocity, coast for one second, and brake to rest.

The research question is whether **favoring clearance during braking, subject to a fixed progress budget**, improves outcomes compared with maximizing progress alone. Consider a straight maneuver that passes near the end of a wall and an angled maneuver that yields almost the same target progress. Both might meet the nominal clearance requirement, but the angled maneuver can leave more space while braking. The planner gives up at most 10% of the best feasible progress in its candidate set to favor that extra space. The cap on the clearance reward prevents the planner from trading progress for surplus beyond two clearance radii.

Dynamic Window Approach already uses braking admissibility, progress to a goal, and clearance in velocity selection. The distinction proposed here is the combination of continuous clearance checks for a three-phase maneuver and a ranking rule that gives the *braking phase* its own clearance objective within a stated progress budget. EGO-Planner tackles a broader 3D problem using gradient-based spline optimization. This implementation is small and deterministic enough to ablate each decision directly. The concepts of motion primitives and checked braking are established. A claim of publication novelty requires a wider literature review, especially against stopping-aware sampling and motion primitive planners.

## Candidate generation and checks

1. Express input points relative to the current position. Sample 24 headings around the horizontal goal bearing, 15 degrees apart. If this first pass finds no advancing maneuver, try 24 interleaved headings offset by 7.5 degrees. For each heading, try 100%, 75%, 50%, and 25% of a cruise speed capped by the speed limit and the rest-to-rest distance to the target. The distance cap is exact for a straight candidate starting from rest. A moving vehicle retains its measured initial velocity.
2. Use the configured acceleration magnitude to reach the selected cruise velocity and again to reach zero at the end. Velocity is affine in time within each phase. Its norm cannot exceed the larger endpoint speed, so the phase respects the speed limit if both endpoint speeds do. Starting above the limit restricts the result to braking.
3. Check each entire motion against clearance spheres around the supplied points. Coast and brake follow line segments. Steering from rest also traces a line segment. For a moving start, split the quadratic steering arc into eight intervals and inflate each chord by `|a| Δt² / 8`. For constant acceleration, the difference between the position curve and the chord at normalized time `s` is `a Δt² (s² - s) / 2`, whose norm is bounded by that inflation. A chord that clears the inflated radius therefore certifies that arc against the supplied points under this motion model. A bound on maneuver reach and segment bounding boxes reduce the number of point distance calculations.
4. Define progress as the drop in horizontal distance to the target between the current position and the candidate’s resting endpoint. Reject candidates with zero or negative progress. Among candidates retaining at least 90% of the best feasible progress, prefer the greatest minimum point-to-segment distance during braking, capped at twice the required clearance. Break ties by greater progress, then fixed enumeration order.
5. If none qualifies, check immediate straight-line braking. Return `hold` with a brake and a separate `brake_clearance_verified` flag. The flag is false for stale or invalid data or an obstructed braking segment. A caller must treat an unverified brake as a stop request with uncertain clearance.

The planner has up to 96 candidates in the first pass or 192 after refinement, with no iterative convergence criterion. Sorting the nearby points by one coordinate takes O(n log n). Worst-case checking remains linear in the number of points per chord, as ranges can overlap in dense scenes.

## Input and output contract

- Use local NED coordinates in meters and velocities in m/s. All points must already be transformed from camera link to this frame using the pose at acquisition. Pass cloud age in seconds using the same clock that stamped the cloud. A fresh empty cloud is a valid observation with no reported points.
- Default limits are 0.75 m clearance, 3 m/s speed, 2 m/s² acceleration, and 0.25 s maximum cloud age. These are simulation defaults. The clearance must account for vehicle radius and the desired margin. Zero or non-finite limits are rejected.
- The return value includes the initial position, velocity and up to three constant-acceleration phases. For phase duration `t`, advance by `p + vt + at²/2` and `v + at`. Skip phases of zero duration. A hold from a moving start means brake first, then hold the resting endpoint. Invalid measured position, velocity, or limits return a hold without executable phases. An invalid mission target suppresses advancement and uses the same braking fallback as reaching the target.
- The target provides horizontal intent. The maneuver does not command a climb or descent. An initial vertical velocity is accounted for while steering or braking; the resulting vertical drift is included in the clearance check.

Clearance applies to the modeled trajectory and supplied points. Camera occlusions, missing returns, sampling density, latency, tracking error, and whether the vehicle can realize the assumed acceleration all limit the conclusion. Empty or unseen space is not independently verified as free. The search can miss narrow passages between sampled headings, and it may stop in traps whose solution requires retreat or a change in altitude. No mission completion or hardware safety guarantee follows from this local check.

## Flight integration

With simulated depth configured, the FSM matches each voxelized cloud to nearby
PX4 odometry in Gazebo time, converts camera points to local NED using the
stock x500 OakD-Lite mount and measured attitude, and plans toward the active
waypoint. Odometry is dated using the latest Gazebo clock at receipt minus the
PX4 estimator lag. The nearest sample must be within 50 ms of acquisition.
Clouds expire after 250 ms of simulation time. A stopped simulator clock also
causes a hold.

The FSM turns toward the waypoint before advancing. Each tick uses a velocity
and acceleration setpoint sampled from the advancing maneuver or verified
braking phase. It requests zero velocity when data is stale or braking
clearance is uncertain. Altitude trim is checked against observed points in
the vertical column after horizontal motion has slowed at the target. Camera
field of view and tracking error limit the observed clearance in both cases.

## Gazebo obstacle course

The course is `config/sim/worlds/obstacle_course.sdf`. It includes the sensor
systems and geodetic settings needed by PX4. Start Gazebo inside the sim
container before PX4, using Gazebo's seeded server mode and the stock models.

```bash
source /workspace/scripts/container/source.sh
set -a
source /workspace/config/sim/sim.env
set +a
px4_dir=/opt/PX4-Autopilot
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$px4_dir/Tools/simulation/gz/models"
export PX4_GZ_WORLD=obstacle_course PX4_SYS_AUTOSTART=4002 HEADLESS=1
gz sim --seed 24 -r -s --headless-rendering /workspace/config/sim/worlds/obstacle_course.sdf &
MicroXRCEAgent udp4 -p 8888 &
cd "$px4_dir/build/px4_sitl_default/rootfs"
../bin/px4 -d
```

Connect a local ground station so PX4 receives a heartbeat. In a second shell,
launch with a copy of `config/ros/drone_params.yaml` using
`return_altitude: 1.5`. The stock course block spans east 7–9 m and is 2 m high.
The mission below uses NED coordinates and crosses the block's east–west span
during both search and return. For a depth-only evaluation, bind the configured
RGB topics to unused names to avoid transferring the separate RGB stream.

```bash
ros2 launch bringup drone.launch.py params_file:=/tmp/issue24-params.yaml log_level:=fsm_node:=debug
```

```bash
ros2 service call /fsm_node/start_search drone_interface/srv/StartSearch \
  '{corners: [{x: -0.52, y: 1.0}, {x: -0.84, y: 12.0}, {x: 0.55, y: 12.0}, {x: 0.87, y: 1.0}], swath_width: 0.97, altitude: 1.5}'
ros2 topic info /fmu/in/trajectory_setpoint
gz topic -e -t /world/obstacle_course/dynamic_pose/info --json-output
```

For the noisy run, copy the stock `OakD-Lite` model into a separate models
directory and prepend it to `GZ_SIM_RESOURCE_PATH`. In the `StereoOV7251`
depth sensor's `camera` block add
`<noise type="gaussian"><mean>0.0</mean><stddev>0.02</stddev></noise>`.
Restart Gazebo and PX4 with the same seed and mission. The seed controls
Gazebo's configured random source. Rendering and flight trajectories can
still vary between runs.

### Issue 24 verification

Both seeded flights on Gazebo Harmonic 8.11.0 passed the first block during
search and return, then landed and disarmed. Clearance is the minimum sampled
distance from the Gazebo vehicle model origin to the first block's collision
box. Planning time measures the local planner call.

| Depth input | Mission outcome | Minimum block clearance | Median / p95 planning |
| --- | --- | ---: | ---: |
| Clean | Landed and disarmed | 0.68 m | 1.93 / 4.61 ms |
| Gaussian, 0.02 m standard deviation | Landed and disarmed | 0.58 m | 16.08 / 35.62 ms |

The noisy flight had intermittent stale-depth holds and resumed as fresh
observations arrived. A stationary measurement of the noisy camera produced a
median temporal standard deviation of 0.019 m over 20 frames.

A separate clear route west of takeoff completed after the depth stream was
restored. While depth was absent the FSM published zero velocity and
acceleration. A waypoint placed inside the first block produced sustained
planner holds instead of completing the waypoint. The ROS graph reported
one publisher on `/fmu/in/trajectory_setpoint`.

## Evaluation for a paper

Test the specific hypothesis that the braking margin reduces near contacts under depth and tracking error, with a measurable progress or mission-time cost. Compare the same candidate generator and clearance checks under two selectors:

| Selector | Selection rule |
| --- | --- |
| Progress baseline | Choose the candidate with the highest progress |
| Braking clearance preference | Keep candidates above 90% of best progress and rank by braking clearance |

In the deterministic test fixture with a target at (20, 0, 0) m and one point at (6, 0.9, 0) m, the progress baseline advances 7.50 m with 0.90 m minimum braking clearance. The braking preference advances 7.10 m with 2.42 m clearance. The numbers describe the modeled maneuver against that point, measured before capping the clearance for ranking. To reproduce the baseline, rerun the fixture with the progress fraction set to 1.0.

Report the thresholds and repeat with different thresholds to show sensitivity. For deterministic unit tests, the planner already covers a mirrored scenario where the straight maneuver is feasible but an angled one offers more braking space. For Gazebo, pair runs by world, start, target, and noise seed when repeatable noise is available. Include an open route, a single obstacle, a narrow passage, and a dead end. Measure minimum clearance against Gazebo ground truth, completion and collision rates, holds with verified or unverified braking, route length, mission duration, and median and 95th percentile planning latency. Log both predicted clearance and ground-truth clearance so the evaluation distinguishes model checks from actual behavior. Add a published baseline before making comparative performance claims beyond the ablation.

Related work: [Dynamic Window Approach](https://doi.org/10.1109/100.580977) and [EGO-Planner](https://doi.org/10.1109/LRA.2020.3047728).
