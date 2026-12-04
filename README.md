# SwathLine

SwathLine runs PX4 survey missions in ROS 2 without needing a physical aircraft. This starter stack is for robotics developers learning PX4/ROS 2 integration and for teams prototyping search and coverage behaviors in Gazebo SITL.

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
./swathline up
./swathline sim
./swathline build
./swathline launch
./swathline mission
```

See [Running the sim](#running-the-sim) for prerequisites, optional graphics setup, and the full command reference.

Read the [MarginNav preprint](docs/paper/marginnav.pdf) for the local planner design, offline selector comparison, and preliminary Gazebo results. The [paper source and data](docs/paper/) include instructions to rebuild the PDF and regenerate its figures and offline measurements.

## Packages

* [`src/ros/swathline_mission`](src/ros/swathline_mission/README.md): the flight state machine node that talks to PX4.
* [MarginNav (`margin_nav`)](src/ros/margin_nav/README.md): local obstacle avoidance, lawnmower coverage path generation, and velocity path following.
* `src/ros/swathline_interfaces`: custom interfaces, currently the `StartSearch` service.
* `src/ros/swathline_bringup`: `swathline.launch.py`, which starts the drone nodes with their parameters.

## Config
```
config/
├── colcon/   colcon_defaults.yaml (build defaults)
├── docker/   compose files (base, nvidia, dri)
├── ros/      swathline.yaml (ROS node parameters)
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

Build, start, and run the sim with `./swathline`, a Docker Compose wrapper. The repository is mounted at `/workspace`:

```
./swathline image    # build the Docker image (slow; only after Dockerfile changes)
./swathline up       # create/start swathline_sim, GPU mode detected automatically
./swathline shell    # open a shell in swathline_sim
./swathline sim      # run PX4 SITL + Gazebo + Micro XRCE-DDS Agent inside swathline_sim
./swathline build    # colcon build the workspace inside swathline_sim
./swathline launch   # launch SwathLine (swathline_bringup) inside swathline_sim
./swathline mission [WIDTH [HEIGHT [SWATH_WIDTH [ALTITUDE]]]]  # send a rectangular search mission
./swathline qgc      # optionally open QGroundControl on the host
./swathline lint     # run clang-tidy inside swathline_sim
./swathline format   # run the clang-format hook on all files
./swathline gpu      # print the detected GPU mode (nvidia|dri|none)
./swathline down     # stop and remove swathline_sim
```

For the Gazebo GUI (rather than headless), run:

```
HEADLESS=0 ./swathline sim
```

The vehicle model, Micro XRCE-DDS Agent port and PX4 parameters are set in [`config/sim/sim.env`](config/sim/sim.env). Add a PX4 parameter as `PX4_PARAM_<NAME>=<value>`. Changes apply on the next `./swathline sim`, no rebuild or restart needed.

The default Gazebo world is PX4's `default` world. The repository also includes a course with static blocks, a pillar, and a wall. When launched with simulated forward depth, the FSM uses MarginNav during search and return. Run `./swathline obstacle-course` with the container and workspace ready and any manually started simulator and mission node stopped. See the [obstacle course setup and verification](docs/margin-nav.md#gazebo-obstacle-course).

Set `SIM_NOISE_SEED=24 ./swathline sim` for repeatable sensor-noise trials. See the
[noise settings and validation](docs/depth-camera.md#seeded-sitl-sensor-noise).

![Obstacle course views from above and from the side](docs/figures/obstacle-course-layout.png)

ROS 2 uses Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, set in the `Dockerfile`). The Micro XRCE-DDS Agent uses Fast DDS internally and talks to the ROS 2 nodes over standard DDS.

GPU acceleration is detected automatically. Options are nvidia (via the NVIDIA Container Toolkit), dri (Intel or AMD, via `/dev/dri`), or software rendering as a fallback. Override with e.g. `SIM_GPU=dri ./swathline up`. GPU access is assigned when the container is created, so run `./swathline down` then `./swathline up` again after changing modes.

Once the sim is running, build the ROS packages, launch the stack, and start a mission (each in its own terminal):

```
./swathline build
./swathline launch
./swathline mission
```

QGroundControl is an optional host application. Run `./swathline qgc` in another terminal; it launches the `QGroundControl` executable from `PATH`. For an AppImage, make it executable and add a symlink named `QGroundControl` in a directory on `PATH`, such as `~/.local/bin`. This command is separate from `./swathline sim` and `./swathline launch`. With the local SITL running, QGroundControl should discover the vehicle through PX4's default local UDP telemetry (port 14550). Confirm the vehicle appears in QGroundControl's vehicle indicator; if it does not, check that host firewall rules allow local UDP telemetry on port 14550.

`./swathline mission` calls `/swathline_mission_node/start_search` with a 20 × 20 m area, 4 m swath, and 10 m altitude by default. Supply `WIDTH HEIGHT SWATH_WIDTH ALTITUDE` in meters to change the example, for example `./swathline mission 30 15 3 12`. The axis-aligned rectangle extends from the origin to `(WIDTH, HEIGHT)`. Node parameters live in [`config/ros/swathline.yaml`](config/ros/swathline.yaml); pass another file with `./swathline launch params_file:=/workspace/<file>.yaml`.

Builds use [`config/colcon/colcon_defaults.yaml`](config/colcon/colcon_defaults.yaml) (symlink install, and `compile_commands.json` for `./swathline lint`).

## Camera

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
`/camera/depth/camera_info`. See the [forward depth camera guide](docs/depth-camera.md)
for topic configuration, pixel-to-3D conversion, timestamps, frame conventions,
verification commands, and native sensor noise support.

## Simulated range finder

The default `gz_x500_depth_range` model combines PX4's forward-facing `gz_x500_depth` camera with the downward-facing lidar geometry from `gz_x500_lidar_down`. Bringup bridges its one-beam Gazebo scan as `/range/down` (`sensor_msgs/msg/Range`), in meters, with frame ID `lidar_sensor_link`. The lidar measures 0.1–100 m. This is sensor output only and does not affect flight control.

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
