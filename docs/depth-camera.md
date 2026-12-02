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
