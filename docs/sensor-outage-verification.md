# Seeded sensor outages (#49)

Outages are disabled by default. Set `SIM_RANGE_OUTAGE_S` and/or
`SIM_DEPTH_OUTAGE_S` to a positive duration in **simulation seconds** to enable
each independently; zero disables that sensor's outage. Durations must be finite
and nonnegative. Outages require an unsigned 32-bit `SIM_NOISE_SEED`.
The course defaults to its scenario seed (24); an explicit environment seed
overrides it. Noise settings remain independent of outages.

The schedule uses a local seeded random generator, independent of Gazebo noise.
Range starts at 18–21 simulation seconds. Depth starts 6–9 seconds after the
planned range end. A disabled range contributes zero duration. Each enabled
sensor has one half-open window `[start, end)`. The same seed and durations
reproduce the **planned** windows, not exact delivery times or flight paths.
These windows fit the existing small course; no #50 route or geometry is added.

## Input paths and semantics

Temporary SDF overlays move only enabled streams onto `/swathline/raw/range`
and `/swathline/raw/depth`. `sensor_outages.py` forwards original Gazebo messages
outside their windows and discards them inside. It never buffers, replays,
changes timestamps, or publishes empty replacements. Disabled streams retain
their original direct path. Physics and other sensors continue running.

The range relay publishes on the scoped topic
`/world/<world>/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan`.
PX4's native `gz_bridge` consumes this directly and publishes uORB
`distance_sensor`; the ROS `/range/down` bridge is separate. The depth relay
publishes `/depth_camera`, consumed by the existing ROS image bridge and
`depth_obstacles`, then MarginNav's `/camera/depth/obstacles` subscription.
Gazebo Harmonic also moves camera calibration when the image topic changes;
the relay forwards `/swathline/raw/camera_info` to `/camera_info` unchanged,
including during outages. Calibration alone cannot create an obstacle cloud;
the converter requires an image with exactly the same timestamp.

The course report records effective durations and planned windows under
`configuration.sensor_outages`, the effective `configuration.noise_seed`, and
`sensor_outages` with seed and actual measurement-time boundaries. Actual start
is the first suppressed sample; actual end is the first forwarded sample after
the window. `last_before_sim_s` and `suppressed_samples` establish the gap.
A null actual boundary means it was not observed (for example, an interrupted
run); it is never replaced by a planned time. Interactive `./swathline sim`
prints the path of its separate `/tmp/swathline-outages-<pid>.json` recording.

## Reproduce

Use the repository Docker SITL image and built ROS workspace, with other
simulator and mission sessions stopped. These checks used PX4 v1.17.0
(`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`), Gazebo Harmonic 8.11.0,
`x500_depth_range`, headless DRI rendering, and zero depth/range noise.

```bash
./swathline up
./swathline build
python3 -m unittest discover -s scripts/container

# Course report; omit either duration to disable that outage independently.
SIM_NOISE_SEED=24 SIM_RANGE_OUTAGE_S=4 SIM_DEPTH_OUTAGE_S=4 \
  ./swathline obstacle-course --report /workspace/log/outages-course.json

# Instrument the actual consumer streams and PX4's estimator topics.
# Run twice with unique filenames; the course refuses to overwrite a report.
for run in 1 2; do
  docker exec --user developer swathline_sim bash -lc \
    "source /workspace/scripts/container/source.sh &&
     SIM_NOISE_SEED=24 SIM_RANGE_OUTAGE_S=4 SIM_DEPTH_OUTAGE_S=4 SIM_DEPTH_STDDEV=0 SIM_RANGE_STDDEV=0 \
     python3 -u /workspace/scripts/container/check_sensor_outages.py \
       --output /workspace/log/outages-check-${run}.json \
       --course-report /workspace/log/outages-course-${run}.json"
done
```

The checker subscribes to the native range topic PX4 uses and the exact ROS
obstacle cloud stream MarginNav uses. It also logs selected fields from
`px4-listener` on `distance_sensor`, `estimator_status_flags`, the three height
aid sources, and `vehicle_local_position` approximately once per simulation
second. Each topic snapshot is sequential, not an atomic estimator snapshot.
It asserts no fresh measurements within either window, measurements before and
afterward, delivery from the other sensor during each window, stale-depth
holds during the depth window, and PX4 height fusion, fallback, and recovery.
These are saved uORB estimator telemetry logs, not a parsed ULog file.

## Recorded SITL evidence

Both runs use seed 24 and 4 s outages per sensor. The committed course reports
and consumer/estimator excerpts are available here:

- [Course run 1](measurements/obstacle-course/outages-seed24-run1.json)
- [Course run 2](measurements/obstacle-course/outages-seed24-run2.json)
- [Consumer counts and PX4 estimator snapshots](measurements/sensor-outages.json)

Full timestamp-by-timestamp checker output remains in `log/outages49-run{1,2}-consumers.json`
(ignored by Git); the committed excerpts include its SHA-256 and selected
unmodified estimator snapshots.

| Sensor | Planned start → end (simulation s) | Run 1 actual start → end | Run 2 actual start → end |
| --- | --- | --- | --- |
| Range | 20.137029 → 24.137029 | 20.140 → 24.140 | 20.140 → 24.140 |
| Depth | 32.656428 → 36.656428 | 32.670 → 36.663 | 32.670 → 36.663 |

Run 1: the last received native range sample was 20.120 s; the next was
24.140 s. Zero range samples arrived within the planned window, while
115 depth obstacle clouds arrived. The last depth obstacle cloud before its
outage was stamped 32.637 s; the first afterward was 36.663 s. Zero fresh
clouds (including empty ones) arrived within that window, while 200 native
range samples arrived. MarginNav logged 53 `Avoidance hold sample: stale_depth`
messages within the depth window. The course completed, landed, and disarmed.

Run 2 reproduced the planned windows exactly and observed the same actual
boundaries. During its range outage 119 depth clouds arrived; during its depth
outage 200 range samples arrived and MarginNav logged 52 stale-depth holds.
Both runs suppressed 200 native range samples and 121 native depth frames.
The second checker also passed all PX4 fusion/fallback/recovery assertions,
and the course completed, landed, and disarmed.

PX4 evidence below comes from run 1; all estimator timestamps are microseconds.
Use advancing `time_last_fuse` and fresh timestamps to establish ongoing fusion;
a stale aid-source message can retain `fused=True` during an outage.

| Phase | Estimator evidence |
| --- | --- |
| Before range outage (sim 18.020 s) | `distance_sensor.timestamp=18026000`, orientation 25; `cs_rng_hgt=True`; range aid `fused=True`, `time_last_fuse=17904000`; valid local height `z=-1.34039`. |
| Range unavailable (sim 22.020 s) | Range reception frozen at `20127000`, range last fuse frozen at `20120000`; fresh status `cs_rng_hgt=False`. Barometer/GNSS `fused=True`, last-fuse times `21896000`/`21936000`. Local position timestamp `22120000`, `z=-1.32446`, `z_valid=True`, `v_z_valid=True`, `dead_reckoning=False`. |
| Range recovery (sim 26.040 s) | Fresh range reception `26023000`; `cs_in_air=True`, `cs_rng_hgt=True`; range aid `fused=True`, `time_last_fuse=25920000`. Local position timestamp `26129000`, `z=-1.36277`, both vertical validity flags true. Recovery occurred in the same flight without a forced descent or PX4 restart. |

See [#47 height-aiding verification](range-height-verification.md) for field
interpretation and the native health hysteresis that can delay recovery after
longer outages. These runs verify 4 s outages; arbitrary durations do not promise
immediate estimator recovery. No estimator health checks are bypassed.

## Checks and limits

- Seven focused Python tests cover default/independent settings, seed
  repeatability, disjoint windows, invalid input, SDF routing, exact boundaries,
  resumption, and incomplete outages.
- Fresh ROS test results: 38 tests, zero errors/failures/skips, using
  `colcon test --base-paths src/ros --test-result-base /tmp/swathline49-test-results
  --return-code-on-test-failure --ctest-args -E '^(lint_cmake|uncrustify)$'`.
  The exclusions match CI; a fresh result directory avoids unrelated historical
  navigator and excluded-linter results in the long-lived container build tree.
- Repository pre-commit checks pass for changed files.
- Standards and spec reviews found no actionable code findings.

All #49 acceptance criteria were verified for the tested four-second outages.
Independent opt-ins and default-disabled routing are also covered by unit tests.
Separate single-sensor SITL flights and longer-duration recovery were not run;
exact full-flight or measurement-sequence reproducibility is not claimed.
The larger obstacle course remains scoped to #50.
