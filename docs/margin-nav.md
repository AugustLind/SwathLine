# MarginNav

MarginNav is an offline-testable local planner in the ROS `margin_nav` library. The planner reads a vehicle position and velocity, a mission target, and a timestamped snapshot of static obstacle points. It returns a short, time-parameterized maneuver or a stop result. The SwathLine mission node uses it during simulated search and return flight.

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

From a clean checkout, build the simulator image and ROS workspace, then run
the recorded survey:

```bash
./swathline image
./swathline up
./swathline build
./swathline obstacle-course
```

The command starts its own PX4 SITL and ROS launch processes. Stop any
separately launched simulator or mission node before running it. Set
`HEADLESS=0` to open the Gazebo GUI.

The run uses the [course world](../config/sim/worlds/obstacle_course.sdf),
[mission polygon and seed](../config/scenarios/obstacle-course.yaml), and
[ROS parameters](../config/ros/obstacle-course.yaml) from the repository.
It prints simulator and ROS logs as it runs. Exit status zero requires the
coverage path to finish and PX4 to report landed and disarmed. A rejected or
aborted mission, simulator failure, or timeout exits unsuccessfully. The
default timeout is 360 seconds, including startup. Use
`./swathline obstacle-course --timeout 480` to allow more time.

The [larger full-area survey](survey-course.md) keeps this small course available
while exercising obstacles in multiple parts of a denser map.

### Reproduce the clean and seeded-noise comparison

Run the two measured conditions sequentially using the same course and seed.
The report paths are relative to the mounted repository. Choose new paths for
each repeat. See [seeded sensor noise](depth-camera.md#seeded-sitl-sensor-noise)
for the noise settings.

```bash
mkdir -p log/course
SIM_DEPTH_STDDEV=0 ./swathline obstacle-course --report log/course/clean.json
SIM_DEPTH_STDDEV=0.02 ./swathline obstacle-course --report log/course/noisy.json
```

New reports include `depth_stddev_m`, `range_stddev_m`, and `noise_seed` after
resolving `config/sim/sim.env` and overrides. Range defaults to clean (0 m);
set `SIM_RANGE_STDDEV=0.02` or `0.05` before `./swathline obstacle-course`
for independent range trials. Historical reports below are preserved.

The reports record the route, seed, simulator settings, ROS parameters, mission
outcome and sample counts. Settings describe the requested configuration.
A failed flight saves the error and any measurements
collected before it stopped. A completed flight with missing pose or timing
samples exits unsuccessfully and records the measurement error.

- **Clearance** is the minimum sampled 3D point-to-solid distance from the
  Gazebo `x500_depth_range_0` model origin to course obstacle solids. Historical
  reports below measured only the first block; current reports measure every
  `obstacle_` box and cylinder, including box yaw.
  The world SDF places this axis-aligned 2 × 2 × 2 m box at (8, 0, 1) m in
  east–north–up coordinates. The sampler reads Gazebo's dynamic world poses
  during the session. A model origin inside the box has zero clearance.
  Vehicle extent and motion between samples are outside this metric.
- **Hold events** count transitions into a planner hold, a stale-depth fallback,
  or a stale-clock/odometry fallback across observed avoidance updates.
  Consecutive updates with the same reason count once. Planner holds include
  intentional braking while turning or reaching a target.
- **Planning latency** is elapsed steady-clock time around
  `margin_nav::plan_local_route`, including calls that return hold. It excludes
  depth processing and updates that skip planning. The report uses the
  nearest-rank p95 of the logged call durations in milliseconds.

#### Recorded comparison

One headless flight per condition used Gazebo Harmonic in the same Docker
container with DRI rendering, PX4 revision `d6f12ad`, and seed 24. Only the
configured depth-noise standard deviation varied.

| Depth condition | Mission outcome | Minimum clearance | Planner / stale depth / stale clock or odometry holds | p95 planning |
| --- | --- | ---: | ---: | ---: |
| [Clean](measurements/obstacle-course/clean.json) | Coverage complete, landed and disarmed | 0.723 m | 12 / 30 / 1 | 26.175 ms |
| [Seeded Gaussian, 0.02 m standard deviation](measurements/obstacle-course/seeded-noise.json) | Coverage complete, timed out during return | 0.542 m | 265 / 396 / 7 | 23.179 ms |

The noisy run recorded more hold events and lower sampled clearance. It stayed
active until the 360-second deadline, so the hold counts cover different
durations. The p95 values describe planner calls that ran during each flight.
Stale-depth updates that skipped planning contribute only to the hold counts.

### Issue 24 verification

Both historical flights on Gazebo Harmonic 8.11.0 used the stock x500 depth model
before the seeded launcher was added. They passed the first block during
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
