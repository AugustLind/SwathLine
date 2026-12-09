# Independent SITL depth and range noise (#48)

Both sensors support zero-mean Gaussian standard deviations of **0 (clean),
0.02 m, and 0.05 m**, selected independently through `SIM_DEPTH_STDDEV` and
`SIM_RANGE_STDDEV`. A nonempty `SIM_NOISE_SEED` enables the overlays; without
it the stock launch remains unchanged. See [configuration](depth-camera.md#seeded-sitl-sensor-noise).
The default seeded depth remains 0.02 m, and range defaults to 0 m.

## Reproduce

Stop other simulator and mission processes first. Use the repository simulator
image, Gazebo Harmonic 8.11.0, PX4 `d6f12ad`, and DRI rendering:

```bash
./swathline up
python3 -m unittest discover -s scripts/container -p 'test_sensor_noise.py'
docker exec --user developer swathline_sim bash -c \
  'source /workspace/scripts/container/source.sh && python3 -u /workspace/scripts/container/check_sensor_noise.py'
```

The script starts six fresh, unarmed PX4 SITL sessions with seed 24 and separate
PX4 working directories. It writes `docs/measurements/sensor-noise.json` and
container logs `/tmp/noise-<depth>-<range>.log`. It measures native Gazebo topics
before ROS conversion or PX4 fusion. `stationary_noise.sdf` uses the obstacle
scene with zero gravity and a ground plane lowered 2 m: the stationary vehicle
has an unclipped downward range near 2.19015 m and a finite forward block view.
This fixture measures sensors; it is not a flight or estimator test.

For each start, collect the first 120 finite central 12×12 depth patches and
200 one-beam scans, independently and asynchronously. Depth is the median of
per-pixel temporal sample standard deviations; range is the sample standard
deviation. These are finite samples, not expected to equal the configured
population standard deviation exactly.

## Measured 2026-12-09

| Effective depth σ (m) | Effective range σ (m) | Measured depth σ (m) | Measured range σ (m) |
| ---: | ---: | ---: | ---: |
| 0 | 0 | 0.0000043 | 0 |
| 0.02 | 0 | 0.01997 | 0 |
| 0.05 | 0 | 0.04995 | 0 |
| 0.02 | 0.02 | 0.01994 | 0.02189 |
| 0.02 | 0.05 | 0.01980 | 0.04519 |
| 0.02 (repeat) | 0.02 (repeat) | 0.02012 | 0.02002 |

The recorded run computed depth variance in float32 (including its ~4 µm clean
roundoff); the script now accumulates in float64 to avoid that roundoff.
Raw results and first-sample SHA-256 hashes are in the JSON artifact.
Changing depth 0 → 0.02 → 0.05 left range exactly constant, including the
first-20-scan hash. Changing range 0 → 0.02 → 0.05 left depth near 0.02 m.
The focused overlay test also parses the effective SDF values at each pair,
checks the scoped lidar topic is retained, and verifies stock files stay intact.

## What a repeated seed reproduces

The two (0.02, 0.02) starts reproduced the first depth patch byte-for-byte
(SHA-256 `8ec8a9918efb48d7853b5738e083d5fc5b38cc3f0f7fd603baba3eaed43f2f76`).
Their first 20 received range samples did **not** match byte-for-byte; their
measured range standard deviations were 0.02189 and 0.02002 m. The seed selects
Gazebo's random initialization, but shared random draws and asynchronous sensor
updates/subscriptions can change the received sequences. Independent effective
settings do not imply independent random streams. No exact range sequence,
full depth sequence, ROS frame delivery, or closed-loop flight repeatability is
claimed. Pair seed, versions, scene, and all settings for comparisons.

## Obstacle-course reports

The course resolves `sim.env` before starting either the simulator or report.
New reports record numeric `depth_stddev_m`, `range_stddev_m`, and `noise_seed`;
the seed comes from the scenario (24). Existing historical reports are unchanged.
The original clean/0.02 m forward-depth comparison remains available:

```bash
SIM_DEPTH_STDDEV=0 SIM_RANGE_STDDEV=0 ./swathline obstacle-course --report /workspace/log/clean-48.json
SIM_DEPTH_STDDEV=0.02 SIM_RANGE_STDDEV=0 ./swathline obstacle-course --report /workspace/log/depth-48.json
SIM_DEPTH_STDDEV=0.02 SIM_RANGE_STDDEV=0.05 ./swathline obstacle-course --report /workspace/log/range-48.json
```

Use new report paths and allow each session to exit before starting the next.
No intermittent sensor outages (#49) are introduced.

The public command `SIM_RANGE_STDDEV=0.02 ./swathline obstacle-course --timeout 360
--report /workspace/log/issue48/course.json` completed coverage, landed, and
disarmed. Its [recorded report](measurements/obstacle-course/range-noise-002.json)
contains effective depth 0 m, range 0.02 m, seed 24, 3,208 pose samples,
294 planning samples, 0.97404 m minimum sampled clearance, and 26.402 ms planning
p95. This is an integration check, not a paired flight-performance comparison.

Both focused overlay tests passed. The ROS suite with CI's `lint_cmake` and
`uncrustify` exclusions completed all five packages successfully, including all
33 bringup tests. `colcon test-result --verbose` additionally read stale results
from older builds and reported 15 pre-existing formatting failures; the fresh
run itself reported no failed tests. Repository pre-commit checks passed.
All #48 acceptance criteria were exercised; exact range sequence repeatability
was not established and is not implied by the seeded configuration.
