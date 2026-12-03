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

Run `./stack sim` and `./stack launch` from the repository root in separate terminals.
With SITL and bringup running, verify from `./stack shell`:

```bash
gz topic -i -t /depth_camera
gz topic -i -t /camera_info
ros2 topic echo /camera/depth/image_raw --once --no-arr
ros2 topic echo /camera/depth/camera_info --once
ros2 topic hz /camera/depth/image_raw
```

Noise support was checked against installed Gazebo Sensors 8.2.2 / Harmonic
([DepthCameraSensor.cc](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8_8.2.2/src/DepthCameraSensor.cc)).
Its native depth rendering path accepts `<camera><noise type="gaussian">` with
`<mean>` and `<stddev>`; bias parameters are ignored and other noise types are
unsupported. Zero mean and standard deviation skip the noise render pass. The
inherited PX4 OakD-Lite model has no noise block, so the default is noise-free.
For #5, configure noise on the source depth sensor SDF and restart simulation;
record the SDF, mean/stddev, Gazebo version, scene, and measured output statistics
with each evaluation. This is a rendering noise model, not a model of stereo
matching failures, dropouts, or distance-dependent uncertainty. This change adds
no noise processor or repeatability guarantee for random samples; distribution
and repeatability measurements remain part of #5.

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
ros2 run bringup depth_obstacles
```

### Verification evidence (#22)

Checked in the Jazzy sim container on 2026-12-02 with Gazebo Sim 8.11.0:

- Built bringup and passed all 32 bringup tests with real ROS messages. The full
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
