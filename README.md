# drone_autonomy_stack

Build and test PX4 drone autonomy missions in ROS 2 without needing a physical aircraft. This starter stack is for robotics developers learning PX4/ROS 2 integration and for teams prototyping search and coverage behaviors in Gazebo SITL.

It gives you a working mission flow. The aircraft arms, takes off, searches a polygon, returns home, and lands. The stack also includes a ROS 2 flight state machine, a polygon coverage planner, a velocity path follower, and a PX4/Gazebo simulation environment.

```mermaid
flowchart LR
    Mission[StartSearch mission request] --> FSM[ROS 2 flight state machine]
    FSM -->|uses| Nav[Coverage planner and velocity follower]
    FSM <--> Bridge[Micro XRCE-DDS Agent]
    Bridge <--> PX4[PX4 SITL]
    PX4 <--> Gazebo[Gazebo world and sensors]
```

The default setup runs headless. Start the simulator, build, launch the stack, and send the example mission from separate terminals:

```bash
./stack up
./stack sim
./stack build
./stack launch
./stack mission
```

See [Running the sim](#running-the-sim) for prerequisites, optional graphics setup, and the full command reference.

## Packages

* [`src/ros/fsm`](src/ros/fsm/README.md): the flight state machine node that talks to PX4.
* [`src/ros/navigator`](src/ros/navigator/README.md): lawnmower coverage path generation and the velocity path follower used by the FSM's search state.
* `src/ros/drone_interface`: custom interfaces, currently the `StartSearch` service.
* `src/ros/bringup`: `drone.launch.py`, which starts the drone nodes with their parameters.

## Config
```
config/
├── colcon/   colcon_defaults.yaml (build defaults)
├── docker/   compose files (base, nvidia, dri)
├── ros/      drone_params.yaml (ROS node parameters)
└── sim/      sim.env (PX4 SITL settings)
```

## Python development tools

Install the pinned Python development tools locally in a virtual environment:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

## Running the sim

Build, start, and run the sim with `./stack`, a Docker Compose wrapper. The repository is mounted at `/workspace`:

```
./stack image    # build the Docker image (slow; only after Dockerfile changes)
./stack up       # create/start sim_container, GPU mode detected automatically
./stack shell    # open a shell in sim_container
./stack sim      # run PX4 SITL + Gazebo + Micro XRCE-DDS Agent inside sim_container
./stack build    # colcon build the workspace inside sim_container
./stack launch   # launch the drone stack (bringup) inside sim_container
./stack mission [WIDTH [HEIGHT [SWATH_WIDTH [ALTITUDE]]]]  # send a rectangular search mission
./stack qgc      # optionally open QGroundControl on the host
./stack lint     # run clang-tidy inside sim_container
./stack format   # run the clang-format hook on all files
./stack gpu      # print the detected GPU mode (nvidia|dri|none)
./stack down     # stop and remove sim_container
```

For the Gazebo GUI (rather than headless), run:

```
HEADLESS=0 ./stack sim
```

The vehicle model, Micro XRCE-DDS Agent port and PX4 parameters are set in [`config/sim/sim.env`](config/sim/sim.env). Add a PX4 parameter as `PX4_PARAM_<NAME>=<value>`. Changes apply on the next `./stack sim`, no rebuild or restart needed.

The default Gazebo world is PX4's `default` world. To use the obstacle course included in this repository, change `PX4_GZ_WORLD=default` to `PX4_GZ_WORLD=obstacle_course` in `config/sim/sim.env`, then run `./stack sim` (use `HEADLESS=0 ./stack sim` to view it). In Gazebo, use the orbit and pan controls to inspect the static colored blocks, pillar, and wall around the takeoff area. The world includes visual and collision geometry for each obstacle. It does not add obstacle avoidance to the flight controller, so the example mission may collide with them.

![Obstacle course views from above and from the side](docs/figures/obstacle-course-layout.png)

ROS 2 uses Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, set in the `Dockerfile`). The Micro XRCE-DDS Agent uses Fast DDS internally and talks to the ROS 2 nodes over standard DDS.

GPU acceleration is detected automatically. Options are nvidia (via the NVIDIA Container Toolkit), dri (Intel or AMD, via `/dev/dri`), or software rendering as a fallback. Override with e.g. `SIM_GPU=dri ./stack up`. GPU access is assigned when the container is created, so run `./stack down` then `./stack up` again after changing modes.

Once the sim is running, build the ROS packages, launch the stack, and start a mission (each in its own terminal):

```
./stack build
./stack launch
./stack mission
```

QGroundControl is an optional host application. Run `./stack qgc` in another terminal; it launches the `QGroundControl` executable from `PATH`. For an AppImage, make it executable and add a symlink named `QGroundControl` in a directory on `PATH`, such as `~/.local/bin`. This command is separate from `./stack sim` and `./stack launch`. With the local SITL running, QGroundControl should discover the vehicle through PX4's default local UDP telemetry (port 14550). Confirm the vehicle appears in QGroundControl's vehicle indicator; if it does not, check that host firewall rules allow local UDP telemetry on port 14550.

`./stack mission` calls `/fsm_node/start_search` with a 20 × 20 m area, 4 m swath, and 10 m altitude by default. Supply `WIDTH HEIGHT SWATH_WIDTH ALTITUDE` in meters to change the example, for example `./stack mission 30 15 3 12`. The axis-aligned rectangle extends from the origin to `(WIDTH, HEIGHT)`. Node parameters live in [`config/ros/drone_params.yaml`](config/ros/drone_params.yaml); pass another file with `./stack launch params_file:=/workspace/<file>.yaml`.

Builds use [`config/colcon/colcon_defaults.yaml`](config/colcon/colcon_defaults.yaml) (symlink install, and `compile_commands.json` for `./stack lint`).

## Camera

`./stack launch` also starts the camera source selected in `config/ros/drone_params.yaml`:

```yaml
camera_bringup:
  ros__parameters:
    camera_source: sim
```

Set `camera_source` to `sim`, `hardware`, or `disabled`, then restart the launch. Bringup reads this value at startup. It cannot be changed while the node is running. Parameter files without a `camera_bringup` section leave the camera disabled.

Both sources publish `/camera/image_raw` (`sensor_msgs/msg/Image`) and `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`). The sim source bridges the RGB camera already included in `gz_x500_depth`. The configured Gazebo topics assume the `default` world and vehicle instance `x500_depth_0`; change `gz_image_topic` and `gz_camera_info_topic` for another world or instance. Inspect available topics with `gz topic -l` inside the sim container.

The hardware source starts `v4l2_camera` for a compatible USB/V4L2 camera. Configure its `video_device`, `image_size`, `pixel_format`, and `output_encoding` under `camera_node.ros__parameters`. The process must have permission to open the device. Docker does not pass cameras through by default; hardware use inside a container also requires a device mapping and access to the device's group. Cameras requiring a vendor-specific driver need another source implementation.

After pulling this camera change, rebuild the image and bringup package:

```bash
./stack image
./stack down
./stack up
./stack build --packages-select bringup
```

Run `./stack sim` and `./stack launch` in separate terminals. Inspect the feed from `./stack shell`:

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /camera/camera_info --once
```

### Forward depth camera

The sim source also bridges the inherited OakD-Lite `StereoOV7251` depth sensor:

| Gazebo topic | ROS topic | ROS type |
| --- | --- | --- |
| `/depth_camera` | `/camera/depth/image_raw` | `sensor_msgs/msg/Image` |
| `/camera_info` | `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` |

These are explicit sensor topics, independent of the world / model instance name.
Set `gz_depth_image_topic` and `gz_depth_camera_info_topic` together under
`camera_bringup.ros__parameters` for a different sensor setup. Omitting both keeps
older RGB-only configurations working. Hardware and disabled sources do not start
the depth bridge. The RGB topics above are unchanged.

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

## Simulated range finder

The default `gz_x500_depth_range` model combines PX4's forward-facing `gz_x500_depth` camera with the downward-facing lidar geometry from `gz_x500_lidar_down`. Bringup bridges its one-beam Gazebo scan as `/range/down` (`sensor_msgs/msg/Range`), in meters, with frame ID `lidar_sensor_link`. The lidar measures 0.1–100 m. This is sensor output only and does not affect flight control.

While SITL and `./stack launch` are running, inspect the readings from `./stack shell`:

```bash
ros2 topic type /range/down
ros2 topic echo /range/down
```

Set `range_finder.ros__parameters.enabled` to `false` in `config/ros/drone_params.yaml` and restart `./stack launch` to omit the ROS range output.

To launch only the camera from a sourced ROS workspace:

```bash
ros2 launch bringup camera.launch.py params_file:=/absolute/path/to/drone_params.yaml
```
