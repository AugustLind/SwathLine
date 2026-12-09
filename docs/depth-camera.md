# Forward depth camera

The sim source also bridges the inherited OakD-Lite `StereoOV7251` depth sensor:

| Gazebo topic | ROS topic | ROS type |
| --- | --- | --- |
| `/depth_camera` | `/camera/depth/image_raw` | `sensor_msgs/msg/Image` |
| `/camera_info` | `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` |

These are explicit sensor topics, independent of the world / model instance name.
Set `gz_depth_image_topic` and `gz_depth_camera_info_topic` together under
`camera_bringup.ros__parameters` for a different sensor setup. Omitting both keeps
older RGB-only configurations working. Hardware and disabled sources do not start
the depth bridge. The RGB topics `/camera/image_raw` and `/camera/camera_info` are unchanged.

Depth images contain 640×480 `32FC1` pixels: single-channel float32 axial depth in
meters, with a 2560-byte row stride. The stock sensor clips at 0.2–19.1 m and requests
30 Hz (actual delivery depends on simulation speed). Reject non-finite, non-positive,
and out-of-range depth values. Use the **depth** CameraInfo, not the RGB calibration.
For pixel `(u, v)` with depth `z`, compute optical coordinates as
`X = (u - K[2]) * z / K[0]`, `Y = (v - K[5]) * z / K[4]`, `Z = z`.
Read K from the message; the verified stock values are `fx = fy ≈ 432.496`,
`cx = 320`, `cy = 240`.

The bridge preserves Gazebo simulation timestamps and the sensor frame ID
`camera_link` on both messages. Pair images and calibration by equal header stamps;
these are simulation times, not wall-clock acquisition times. The stock model uses
`camera_link` for both RGB and depth even though image projection uses optical axes
(right, down, forward). The physical Gazebo link uses forward, left, up: convert
optical `(X, Y, Z)` to link `(Z, -X, -Y)` before applying its physical pose.
Bringup does not publish a camera TF tree or rename this frame to imply one exists.

Run `./swathline sim` and `./swathline launch` from the repository root in separate terminals.
With SITL and swathline_bringup running, verify from `./swathline shell`:

```bash
gz topic -i -t /depth_camera
gz topic -i -t /camera_info
ros2 topic echo /camera/depth/image_raw --once --no-arr
ros2 topic echo /camera/depth/camera_info --once
ros2 topic hz /camera/depth/image_raw
```

## Seeded SITL sensor noise

Set `SIM_NOISE_SEED` to an unsigned 32-bit integer to start Gazebo with that
seed. With the seed unset, `./swathline sim` uses the existing stock launch.
Set these values in `config/sim/sim.env` or pass them to `./swathline sim`:

| Setting | Default in a seeded run | Measurement |
| --- | ---: | --- |
| `SIM_DEPTH_STDDEV` | 0.02 | Forward depth in meters per pixel |
| `SIM_RANGE_STDDEV` | 0 | Downward lidar range in meters |
| `SIM_GYRO_STDDEV` | 0 | Base IMU angular velocity in rad/s per axis |
| `SIM_ACCEL_STDDEV` | 0 | Base IMU linear acceleration in m/s² per axis |
| `SIM_GPS_STDDEV` | 0 | Gazebo NavSat horizontal and vertical position in meters |

Positive values apply zero-mean Gaussian noise at the Gazebo sensor source.
For depth and range, use 0 (clean), 0.02, or 0.05 m standard deviation;
other finite nonnegative values are accepted. Both stock sensors are clean.
Zero preserves the stock depth setting and explicitly selects zero range noise.
Zero for IMU/GPS preserves stock settings, including stock IMU noise.
Gazebo GPS velocity retains its stock settings. Temporary SDF overlays use the
installed PX4 models and are removed when the launch exits. PX4 receives the
native IMU and NavSat data, and the existing depth bridge and obstacle converter
consume the noisy camera frames. The range overlay keeps the scoped scan topic
used independently by PX4 and the ROS range bridge; the noise is applied before
either consumer. Selecting one standard deviation does not change the other.

```bash
PX4_GZ_WORLD=obstacle_course SIM_NOISE_SEED=24 ./swathline sim
```

For a paired depth control, use the same command with `SIM_DEPTH_STDDEV=0`.
Keep the Gazebo version, model, scene, sensor settings, and seed fixed. Compare
measurements at equivalent simulation times. Renderer and process scheduling
can change which frames ROS receives and how a closed-loop flight evolves.
The depth model applies additive rendering error with a constant standard
deviation.

### Stationary depth and range sweep (#48)

See [noise-level verification](sensor-noise-verification.md) for the repeatable
SITL command, measured 0 / 0.02 / 0.05 m levels, independent-setting checks,
and seed-repeatability limits for both sensors.

### Independent seeded outages (#49)

`SIM_RANGE_OUTAGE_S` and `SIM_DEPTH_OUTAGE_S` independently enable one outage
per sensor when positive (simulation seconds; both default to zero).
Set `SIM_NOISE_SEED` for repeatable planned windows. See
[outage verification](sensor-outage-verification.md) for course commands,
actual consumer-stream checks, PX4 estimator fallback/recovery, and reports.

### Earlier depth verification

On Gazebo Harmonic 8.11.0, three seed-24 obstacle-course starts used 0.002 rad/s
gyro, 0.02 m/s² accelerometer, and 0.5 m GPS position settings. Each run
delivered PX4 odometry, ROS depth images, and obstacle clouds. With the vehicle
stationary, the median per-pixel temporal standard deviation over 24 center
patches was approximately 0 m for the depth control and 0.01990 m and
0.01968 m for the two 0.02 m depth runs. The first received finite 12×12 patch
matched byte-for-byte across the two noisy runs. The frame batches were
collected asynchronously through ROS.

## Static obstacle points

With sim depth configured, `camera.launch.py` also starts `depth_obstacles`.
It publishes `/camera/depth/obstacles` (`sensor_msgs/msg/PointCloud2`, XYZ float32)
using sensor-data QoS. Subscribe with best-effort QoS. An empty view produces a
zero-point cloud so consumers can distinguish it from missing sensor input.

The converter pairs depth Image and CameraInfo by **exact simulation timestamp**
with a bounded queue of 10. It requires matching `camera_link` headers, dimensions,
valid focal lengths, and `32FC1` depth. Malformed pairs are dropped with a throttled
warning. It respects row padding and byte order. It excludes non-finite readings
and depths outside 0.2–19.1 m, inclusive; set `min_depth` and `max_depth` under
`depth_obstacles.ros__parameters` if the source sensor's clipping limits change.

Each valid pixel becomes `(z, -(u-cx)*z/fx, -(v-cy)*z/fy)` in the physical
`camera_link` frame (forward, left, up). The cloud retains the depth image's frame
and timestamp. Standalone camera launch publishes the original projected points.
Full drone launch replaces occupied 0.12 m voxels with their centers to fit the
planning loop's transport and processing budget. The FSM increases clearance by
half the voxel diagonal to cover the points that each center represents. Ground and other visible surfaces are
included; consumers must apply their own clearance and planning policy.

```bash
ros2 topic echo /camera/depth/obstacles --once --no-arr --qos-reliability best_effort
# Standalone converter, with the depth bridge already running:
ros2 run swathline_bringup depth_obstacles
```

### Verification evidence (#22)

Checked in the Jazzy sim container on 2026-12-02 with Gazebo Sim 8.11.0:

- Built swathline_bringup and passed all 32 swathline_bringup tests with real ROS messages. The full
  workspace test run passed with CI's `lint_cmake` / `uncrustify` exclusions.
  Running those excluded checks separately exposes existing C++/CMake formatting
  failures outside this change.
- Loaded `config/sim/worlds/obstacle_course.sdf` with the stock OakD-Lite camera
  held static at world `(0, 0, 1)`, facing +X, and launched the actual
  `camera.launch.py` bridge and converter. The first block's front face is at
  world X=7 m. A best-effort subscriber received 156,805 points, including 9,801
  front-face points within the central ±0.8 m in Y and Z. Their median forward
  coordinate was 6.988 m, within the 0.04 m check tolerance.
- Repeated with native depth-camera Gaussian noise (mean 0 m, stddev 0.02 m).
  The front-face median was 6.987 m; its measured standard deviation was between
  0.01 and 0.04 m. Every published forward coordinate equaled the corresponding
  valid input float32 depth exactly in both runs, and cloud/image headers matched.
  These checks establish measurement preservation; they do not establish random
  sequence repeatability or a full sensor noise characterization.
