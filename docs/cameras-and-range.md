# Cameras and range finder

## RGB camera

`./swathline launch` also starts the camera source selected in `config/ros/swathline.yaml`:

```yaml
camera_bringup:
  ros__parameters:
    camera_source: sim
```

Set `camera_source` to `sim`, `hardware`, or `disabled`, then restart the launch. Bringup reads this value at startup. It cannot be changed while the node is running. Parameter files without a `camera_bringup` section leave the camera disabled.

Both sources publish `/camera/image_raw` (`sensor_msgs/msg/Image`) and `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`). The sim source bridges the RGB camera already included in `gz_x500_depth`. The configured Gazebo topics assume the `default` world and vehicle instance `x500_depth_0`; change `gz_image_topic` and `gz_camera_info_topic` for another world or instance. Inspect available topics with `gz topic -l` inside the sim container.

The hardware source starts `v4l2_camera` for a compatible USB/V4L2 camera. Configure its `video_device`, `image_size`, `pixel_format`, and `output_encoding` under `camera_node.ros__parameters`. The process must have permission to open the device. Docker does not pass cameras through by default; hardware use inside a container also requires a device mapping and access to the device's group. Cameras requiring a vendor-specific driver need another source implementation.

To rebuild the image and camera package:

```bash
./swathline image
./swathline down
./swathline up
./swathline build --packages-select swathline_bringup
```

Run `./swathline sim` and `./swathline launch` in separate terminals. Inspect the feed from `./swathline shell`:

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /camera/camera_info --once
```

The sim source also publishes `/camera/depth/image_raw` and
`/camera/depth/camera_info`. See the [forward depth camera guide](depth-camera.md)
for topic configuration, pixel-to-3D conversion, timestamps, frame conventions,
verification commands, and native sensor noise support.

## Simulated range finder

The default `x500_depth_range` model combines PX4's forward-facing `gz_x500_depth` camera with the downward-facing lidar geometry from `gz_x500_lidar_down`. Bringup bridges its one-beam Gazebo scan as `/range/down` (`sensor_msgs/msg/Range`), in meters, with frame ID `lidar_sensor_link`. The lidar measures 0.1–100 m. PX4's native Gazebo bridge independently receives the scoped scan topic and EKF2 conditionally uses it for height aiding. The mission continues to use PX4's fused local vertical position. See [range height verification](range-height-verification.md) for the data path, estimator conditions, and fusion/loss/recovery check.

Set `SIM_NOISE_SEED=24` and `SIM_RANGE_STDDEV=0`, `0.02`, or `0.05`
(meters standard deviation) in the [seeded SITL configuration](depth-camera.md#seeded-sitl-sensor-noise).
This setting is independent of `SIM_DEPTH_STDDEV`. See the
[stationary measurements](sensor-noise-verification.md).

While SITL and `./swathline launch` are running, inspect the readings from `./swathline shell`:

```bash
ros2 topic type /range/down
ros2 topic echo /range/down
```

Set `range_finder.ros__parameters.enabled` to `false` in `config/ros/swathline.yaml` and restart `./swathline launch` to omit the ROS range output.

To launch only the camera from a sourced ROS workspace:

```bash
ros2 launch swathline_bringup camera.launch.py params_file:=/absolute/path/to/swathline.yaml
```
