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

Recorded verification: [run report](measurements/survey-course/README.md).
