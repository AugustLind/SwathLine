# SwathLine

**Polygon survey missions with ROS 2, PX4 SITL, and Gazebo**

SwathLine flies a simulated quadrotor through a complete survey mission. A
coverage planner turns a polygon into back-and-forth passes, and the MarginNav
local planner uses forward depth data to avoid obstacles during the survey and
return flight.

## Obstacle-course demo

![Top-down replay of the PX4 flight path around a block within the survey area](docs/figures/obstacle-course-run.gif)

This 14-second replay shows PX4 ground-truth position from a completed run of
the quick-start command. The dashed outline is the requested survey polygon,
the orange block is the obstacle footprint, and the blue trace is the path the
aircraft flew. The elapsed time and height readouts show the flight from arming
through landing. [Course configuration and verification](docs/margin-nav.md#gazebo-obstacle-course)

## Quick start

Install Docker with the Compose plugin, then clone and build SwathLine.

```bash
git clone https://github.com/AugustLind/SwathLine.git
cd SwathLine
./swathline image
./swathline up
./swathline build
./swathline obstacle-course
```

The course command starts PX4 SITL, Gazebo, and the ROS nodes, then sends the
survey mission. A successful run ends with
`Obstacle course successful: coverage completed, landed and disarmed.`

The simulator runs headless by default. With a local X11 display available to
Docker, use `HEADLESS=0 ./swathline obstacle-course` to watch in Gazebo. See the
[simulation guide](docs/simulation.md#running-the-sim) for display and GPU setup.

With the container running and the workspace built, run each command in its own
terminal. Wait for the simulator and ROS nodes to start before sending the
mission.

```bash
./swathline sim
./swathline launch
./swathline mission 30 15 3 12
```

This requests a 30 × 15 m rectangular survey with a 3 m swath width at 12 m
altitude. Run `./swathline mission` without arguments for the default survey.
When finished, run `./swathline down`. [CLI reference](docs/simulation.md#running-the-sim)

## Guides

MarginNav checks whether a candidate motion can reach its target speed, make
progress, and brake with clearance from observed obstacles. It favors more
braking clearance among candidates close to the best available progress.
[Planner design and flight integration](docs/margin-nav.md)

*MarginNav: Braking-Clearance Preference for Quadrotor Local Planning* describes
the planner, its offline selector comparison, and preliminary Gazebo results.
[Preprint PDF](docs/paper/marginnav.pdf) · [Source and evaluation data](docs/paper/)

| Topic | Guide |
| --- | --- |
| Build, Docker, GPU, and QGroundControl | [Simulation setup](docs/simulation.md) |
| Package layout and mission control flow | [ROS architecture](docs/architecture.md) |
| RGB camera sources and down-facing range finder | [Cameras and range finder](docs/cameras-and-range.md) |
| Depth topics, frames, and simulated noise | [Forward depth camera](docs/depth-camera.md) |

For a larger, denser map and full-area survey, see the [survey course](docs/survey-course.md).
