# Full-area survey verification — 2026-12-09

One headless clean flight completed all eight assigned route segments, returned
home, landed, and disarmed. Gazebo reported no obstacle contacts. The minimum
sampled model-origin clearance over all 12 obstacle solids was **0.853 m**.

![Assigned survey legs, obstacle geometry, and sampled flight](trajectory.svg)

## Reproduction

Built the ROS workspace from main `cbe6294` plus this change. Environment:
Gazebo Harmonic 8.15.0, PX4 `d6f12ad`, existing Docker simulator with DRI
rendering, seed 24. Depth and range had zero added noise and no outages;
IMU/GPS used their stock settings. Start with `./swathline up` and
`./swathline build`, then:

```bash
mkdir -p log/survey-course
set -o pipefail
SIM_DEPTH_STDDEV=0 SIM_RANGE_STDDEV=0 SIM_RANGE_OUTAGE_S=0 SIM_DEPTH_OUTAGE_S=0 \
  ./swathline obstacle-course --scenario survey-course \
  --report log/survey-course/clean.json 2>&1 | tee log/survey-course/clean.log
```

Use fresh output filenames. The larger course, full layout, measurement
semantics, and original quick-check command are documented in
[the scenario guide](../../survey-course.md).

## Clean-flight results

[Raw JSON](clean.json) includes resolved configuration, every obstacle's
geometry/minimum, a 2 Hz ENU trajectory, and mission events.
[Mission log excerpt](mission.log) confirms segments 1–8, return, landing, and
disarm. The runner exited **0**, with `mission_outcome: completed`,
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
(the plot is downsampled to 2 Hz). They give spatial evidence in the western,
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

[Runtime contact-topic evidence](contact-topics.txt) lists all 12 sensor topics
and confirms a Gazebo Contacts publisher and recorder subscriber for the first
block. Contact monitoring is independent of the sampled center-distance metric.

## Failure and focused checks

A separate `--timeout 45` run exited **1** with
`mission_outcome: unsuccessful`, `successful: false`, and
`error: timed out waiting for the mission result`. It retained 1,897 pose
samples, 148 planning samples (p95 12.462 ms), hold counts,
trajectory, completed-segment events, and per-obstacle clearance. See
[timeout.json](timeout.json). Reproduce with a fresh report filename:

```bash
./swathline obstacle-course --scenario survey-course --timeout 45 \
  --report log/survey-course/timeout.json
```

The report's `mission_outcome` describes the FSM result. `successful` additionally
requires measurement completeness and no reported contacts; `error` explains
any failed validation.

The east–west rectangle also exposed a sweep-axis roundoff error in the existing
coverage generator: before the fix it dropped the north boundary and shortened
the south boundary. The regression test
`Lawnmower.CoversBothBoundariesOfEastWestRectangle` failed before the fix and
passes after preserving exact cardinal axes. It checks all four full-length
legs through the public coverage generator.

- All 14 coverage/follower/local-planner tests pass.
- All 11 container measurement/noise/outage unit tests pass.
- The full ROS test run passed the 33 bringup Python tests. It reported existing
  `margin_nav` ament CMake indentation and uncrustify failures in files using the
  repository's CMake/clang-format style. These style failures are not resolved
  here. The workspace also contains stale test-result artifacts from old package
  names, so the aggregate `colcon test-result` count includes those old results.
- The CI-equivalent full package run passes:
  `colcon test --base-paths src/ros --event-handlers console_direct+ --ctest-args -E '^(lint_cmake|uncrustify)$'`.
  This uses the same style-linter exclusions as `.github/workflows/ros-ci.yml`.
- Repository pre-commit checks pass for the changed files.

Acceptance criteria not verified: **none** for this single clean run and timeout
check. This is not a repeatability or noisy-input study. Assigned-route completion
is verified; actual camera-footprint coverage and continuous rotor clearance are
not measured. Sampled model-origin clearance is not a swept-volume guarantee;
no-collision evidence comes from Gazebo's obstacle contact sensors as well as the
trajectory and clearance samples.
