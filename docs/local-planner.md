# Static obstacle planning with a braking clearance preference

Issue #23 implements an offline-testable local planner in the ROS `navigator` library. The planner reads a vehicle position and velocity, a mission target, and a timestamped snapshot of static obstacle points. It returns a short, time-parameterized maneuver or a stop result. The FSM and ROS transport integration belong to #24.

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

## Evaluation for a paper

Test the specific hypothesis that the braking margin reduces near contacts under depth and tracking error, with a measurable progress or mission-time cost. Compare the same candidate generator and clearance checks under two selectors:

| Selector | Selection rule |
| --- | --- |
| Progress baseline | Choose the candidate with the highest progress |
| Braking clearance preference | Keep candidates above 90% of best progress and rank by braking clearance |

In the deterministic test fixture with a target at (20, 0, 0) m and one point at (6, 0.9, 0) m, the progress baseline advances 7.50 m with 0.90 m minimum braking clearance. The braking preference advances 7.10 m with 2.42 m clearance. The numbers describe the modeled maneuver against that point, measured before capping the clearance for ranking. To reproduce the baseline, rerun the fixture with the progress fraction set to 1.0.

Report the thresholds and repeat with different thresholds to show sensitivity. For deterministic unit tests, the planner already covers a mirrored scenario where the straight maneuver is feasible but an angled one offers more braking space. For Gazebo, pair runs by world, start, target, and noise seed when repeatable noise is available. Include an open route, a single obstacle, a narrow passage, and a dead end. Measure minimum clearance against Gazebo ground truth, completion and collision rates, holds with verified or unverified braking, route length, mission duration, and median and 95th percentile planning latency. Log both predicted clearance and ground-truth clearance so the evaluation distinguishes model checks from actual behavior. Add a published baseline before making comparative performance claims beyond the ablation.

Related work: [Dynamic Window Approach](https://doi.org/10.1109/100.580977) and [EGO-Planner](https://doi.org/10.1109/LRA.2020.3047728).
