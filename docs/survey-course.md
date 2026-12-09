# Full-area Gazebo survey

This course exercises MarginNav across a 30 × 12 m search area rather than
only around the first block of the small demonstration. Build from current
sources before running:

```bash
./swathline image
./swathline up
./swathline build
mkdir -p log/survey-course
set -o pipefail
SIM_DEPTH_STDDEV=0 SIM_RANGE_STDDEV=0 SIM_RANGE_OUTAGE_S=0 SIM_DEPTH_OUTAGE_S=0 \
  ./swathline obstacle-course --scenario survey-course \
  --report log/survey-course/clean.json 2>&1 | tee log/survey-course/clean.log
```

Stop other simulator and mission sessions first. Headless is the default;
`HEADLESS=0` opens Gazebo. The larger scenario has a 900 s wall-clock deadline,
including startup. `--timeout SECONDS` overrides it. Reports refuse to overwrite
an existing file. Without `--report`, the larger course creates a unique JSON
file under `log/survey-course/` and prints its path. The existing quick check is
still `./swathline obstacle-course` (360 s deadline).

## Area and obstacle layout

The checked-in [scenario](../config/scenarios/survey-course.yaml) requests
north −6…6 m, east 2…32 m, at 1.5 m above takeoff, with a 4 m swath. Coordinates
in the mission are local NED (`x` north, `y` east); the
[Gazebo world](../config/sim/worlds/survey_course.sdf) uses ENU (`x` east,
`y` north, `z` up). The long-axis lawnmower has four 30 m survey legs at north
6, 2, −2, and −6 m, connected alternately at east 32 and 2 m. Transit starts
at home, and the mission returns home after all eight segments (initial
transit, four survey legs, three connectors).

The layout takes inspiration from [EGO-Planner's demonstrations](https://github.com/ZJU-FAST-Lab/ego-planner#readme): obstacles are spread over the map, with room to steer around them
and passages between neighboring objects. It is a hand-authored fixture,
not a copy of an EGO-Planner benchmark and not a planner comparison.

| Obstacle | East, north (m) | Geometry | Expected encounter |
| --- | --- | --- | --- |
| block_west | 8, 6 | 2 × 2 × 3 m box | First leg |
| pillar_gap_a | 17, 6 | radius 0.6 m, height 4 m | First leg |
| pillar_east | 24, 6 | radius 0.8 m, height 4 m | First leg |
| wall_east | 23, 2 | 1 × 2.5 × 3 m wall, yaw 0.25 rad | Second leg |
| block_middle | 12, 2 | 2 × 1.5 × 3 m box | Second leg |
| pillar_gap_b | 17, 1.5 | radius 0.6 m, height 4 m | Second leg; 3.3 m opening to gap_a |
| pillar_middle | 17, −2 | radius 0.7 m, height 4 m | Third leg |
| wall_south | 9, −6 | 1 × 2.5 × 3 m wall, yaw −0.25 rad | Fourth leg |
| block_south | 26, −6 | 2 × 2 × 3 m box | Fourth leg |
| block_gap | 22, −7.5 | 1.5 × 1 × 2 m box | Southern passage boundary |
| pillar_north | 29, 8 | radius 0.7 m, height 4 m | Northern boundary |
| block_edge | 5, −8 | 2 × 1 × 3 m box | Southern boundary |

All obstacles are static, visible collision solids rooted at ground level.
Their names have the `obstacle_` prefix in the SDF. Survey endpoints remain
outside obstacle solids. Coverage here means completion of the assigned
coverage route with local deviations around occupied space; it does not
measure camera footprint coverage of every free ground cell.

## Evidence and failure behavior

The JSON records the selected world and mission, ROS parameters, resolved
noise/outage settings, mission outcome and error, ground-truth pose count,
minimum sampled clearance over **all** obstacle solids, per-obstacle minima
with time and ENU position, a 2 Hz trajectory, completed-segment/return/landing
messages, hold events, and nearest-rank p95 planning time. Clearance uses the
actual yaw of boxes and the radius/height of cylinders. It is a model-origin
distance, not rotor clearance or a continuous-time guarantee. Hold and timing
semantics match the [small-course measurements](margin-nav.md#gazebo-obstacle-course).

The larger world adds Gazebo contact sensors on every obstacle. Any reported
obstacle contact makes the run unsuccessful even if the mission completes.
Mission success requires the FSM's result after route completion, return,
landing, and PX4 disarm. Missing pose/timing measurements, a rejected or
aborted mission, child-process failure, interruption, or deadline expiration
returns nonzero and sets `successful` to false; the JSON retains the error and measurements collected so far.
The reproduction command also retains console logs, with `pipefail` preserving
the runner's exit status.

A quick failure reproduction, using a fresh report path:

```bash
./swathline obstacle-course --scenario survey-course --timeout 1 \
  --report log/survey-course/timeout.json
# Expected: exit 1, mission_outcome=unsuccessful, a timed-out error.
```

## Recorded verification — 2026-12-09

Built main `cbe6294` plus recording commit `9cdc2ca`. Gazebo Harmonic 8.15.0,
PX4 `d6f12ad`, Docker with DRI rendering, seed 24; zero added depth/range noise
and no outages, stock IMU/GPS settings.

![Survey legs, obstacles, and sampled flight](measurements/survey-course/trajectory.png)

## Clean-flight results

[Clean summary](measurements/survey-course/clean.json) records configuration
references, all obstacle minima, metrics, and mission completion events. The runner exited **0**, with `mission_outcome: completed`,
`successful: true`, and no error.

| Measurement | Result |
| --- | ---: |
| Ground-truth pose samples | 12,090 |
| Minimum sampled clearance, all obstacle solids | 0.853390 m |
| Gazebo obstacle contacts | 0 |
| Hold events: planner / stale depth / stale odometry | 25 / 25 / 126 |
| Planning calls | 1,913 |
| p95 planning latency | 159.324 ms |

The p95 is steady-clock duration of planner calls, not simulation time or a
latency target. Clean depth still produced stale-input holds under execution
load. These are recorded rather than filtered out. Ground-truth recording
spans simulation time 1.739–131.575 s; the wall-clock deadline was 900 s.

### Avoidance across the area

The solid blue trace deviates around obstacles on all four dashed survey legs.
The following minima are sampled from Gazebo at the full pose callback rate
(the plot uses 2 Hz samples). They give spatial evidence in the western,
eastern, middle, and southern parts of the map:

| Leg / obstacle | Obstacle center east, north (m) | Vehicle east, north at closest sample (m) | Clearance (m) |
| --- | --- | --- | ---: |
| 1 / block_west | 8, 6 | 6.38, 7.59 | 0.853 |
| 1 / pillar_east | 24, 6 | 25.04, 7.53 | 1.048 |
| 2 / wall_east | 23, 2 | 24.38, −0.24 | 1.291 |
| 2 / block_middle | 12, 2 | 10.94, 3.66 | 0.908 |
| 3 / pillar_middle | 17, −2 | 17.07, −3.98 | 1.279 |
| 4 / wall_south | 9, −6 | 10.23, −3.93 | 1.080 |
| 4 / block_south | 26, −6 | 27.28, −4.02 | 1.015 |

### Failure verification and checks

A separate `--timeout 45` run exited **1** with `successful: false` and
`error: timed out waiting for the mission result`. It retained 1,897 poses,
148 planning calls (p95 12.462 ms), holds, trajectory, completed segments,
and obstacle clearances. See the [timeout summary](measurements/survey-course/timeout.json).
To reproduce, use the command above with `--timeout 45` and a fresh report path.

Checked-in JSON files are curated summaries. Full runtime reports and console
logs belong under ignored `log/`; the runner continues retaining full diagnostics
on success and failure. The plot was generated from the clean report's 2 Hz
trajectory. During the clean run all 12 Gazebo contact sensor topics were present,
and the contact publisher/recorder subscription was checked.

All 14 planner/coverage tests, 11 container measurement/sensor tests, and 33
bringup tests pass, as do pre-commit checks. The full package run passes using
CI's exclusions: `colcon test --base-paths src/ros --event-handlers console_direct+ --ctest-args -E '^(lint_cmake|uncrustify)$'`.
Unfiltered CMake/uncrustify checks report existing style conflicts.

The rectangle regression failed before preserving exact cardinal sweep axes
and passes afterward; it verifies all four full-length legs through the existing
coverage generator.

Acceptance criteria not verified: **none** for this single clean run and timeout
check. No repeatability or noisy-input claim is made. Coverage means assigned-route
completion. Sampled model-origin clearance is not a continuous vehicle-body
clearance guarantee; Gazebo contacts provide independent collision evidence.
