# Running SwathLine in simulation

Use Docker with the Compose plugin and run these commands from the checkout root. For a fresh checkout, run `./swathline image` before `./swathline up`.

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
./swathline image    # build the Docker image (first setup or after Dockerfile changes)
./swathline up       # create/start swathline_sim, GPU mode detected automatically
./swathline shell    # open a shell in swathline_sim
./swathline sim      # run PX4 SITL + Gazebo + Micro XRCE-DDS Agent inside swathline_sim
./swathline build    # colcon build the workspace inside swathline_sim
./swathline launch   # launch SwathLine (swathline_bringup) inside swathline_sim
./swathline mission [WIDTH [HEIGHT [SWATH_WIDTH [ALTITUDE]]]]  # send a rectangular search mission
./swathline obstacle-course [--timeout SECONDS] [--report PATH]  # run the scripted survey and wait for landing
./swathline qgc      # optionally open QGroundControl on the host
./swathline lint     # run clang-tidy inside swathline_sim
./swathline format   # run the clang-format hook on all files
./swathline gpu      # print the detected GPU mode (nvidia|dri|none)
./swathline down     # stop and remove swathline_sim
```

The simulator runs headless by default. With a local X11 display accessible
to Docker, set `HEADLESS=0` to open the Gazebo GUI. `./swathline up` tries
to grant Docker access using `xhost`.

```
HEADLESS=0 ./swathline sim
# Or run the scripted survey with the GUI
HEADLESS=0 ./swathline obstacle-course
```

The vehicle model, Micro XRCE-DDS Agent port and PX4 parameters are set in [`config/sim/sim.env`](../config/sim/sim.env). Add a PX4 parameter as `PX4_PARAM_<NAME>=<value>`. Changes apply on the next `./swathline sim`, no rebuild or restart needed.

The default Gazebo world is PX4's `default` world. The repository also includes a course with static blocks, a pillar, and a wall. When launched with simulated forward depth, the FSM uses MarginNav during search and return. Run `./swathline obstacle-course` with the container and workspace ready and any manually started simulator and mission node stopped. See the [obstacle course setup and verification](margin-nav.md#gazebo-obstacle-course).

Set `SIM_NOISE_SEED=24 ./swathline sim` for repeatable sensor-noise trials. See the
[noise settings and validation](depth-camera.md#seeded-sitl-sensor-noise).

![Obstacle course views from above and from the side](figures/obstacle-course-layout.png)

ROS 2 uses Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, set in the `Dockerfile`). The Micro XRCE-DDS Agent uses Fast DDS internally and talks to the ROS 2 nodes over standard DDS.

GPU acceleration is detected automatically. Options are nvidia (via the NVIDIA Container Toolkit), dri (Intel or AMD, via `/dev/dri`), or software rendering as a fallback. Override with e.g. `SIM_GPU=dri ./swathline up`. GPU access is assigned when the container is created, so run `./swathline down` then `./swathline up` again after changing modes.

Once the sim is running, build the ROS packages, launch the stack, and start a mission (each in its own terminal):

```
./swathline build
./swathline launch
./swathline mission
```

QGroundControl is an optional host application. Run `./swathline qgc` in another terminal; it launches the `QGroundControl` executable from `PATH`. For an AppImage, make it executable and add a symlink named `QGroundControl` in a directory on `PATH`, such as `~/.local/bin`. This command is separate from `./swathline sim` and `./swathline launch`. With the local SITL running, QGroundControl should discover the vehicle through PX4's default local UDP telemetry (port 14550). Confirm the vehicle appears in QGroundControl's vehicle indicator; if it does not, check that host firewall rules allow local UDP telemetry on port 14550.

`./swathline mission` calls `/swathline_mission_node/start_search` with a 20 × 20 m area, 4 m swath, and 10 m altitude by default. Supply `WIDTH HEIGHT SWATH_WIDTH ALTITUDE` in meters to change the example, for example `./swathline mission 30 15 3 12`. The axis-aligned rectangle extends from the origin to `(WIDTH, HEIGHT)`. Node parameters live in [`config/ros/swathline.yaml`](../config/ros/swathline.yaml); pass another file with `./swathline launch params_file:=/workspace/<file>.yaml`.

Builds use [`config/colcon/colcon_defaults.yaml`](../config/colcon/colcon_defaults.yaml) (symlink install, and `compile_commands.json` for `./swathline lint`).
