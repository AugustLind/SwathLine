# SwathLine

SwathLine runs polygon survey missions in Gazebo with PX4 SITL and ROS 2.
The simulated aircraft takes off, covers the survey area, uses the MarginNav
local planner to avoid obstacles, then returns home and lands.

## Obstacle-course demo

![Top-down replay of the PX4 flight path around a block within the survey area](docs/figures/obstacle-course-run.gif)

The 14-second replay uses PX4 ground-truth position telemetry from a completed run of
`./swathline obstacle-course`. The dashed outline marks the requested survey
area and the filled rectangle shows the obstacle footprint.

## Run it

From the checkout root with Docker and the Compose plugin installed, run:

```bash
./swathline image
./swathline up
./swathline build
./swathline obstacle-course
```

The final command starts the simulator and ROS nodes, sends the survey mission,
and waits for coverage completion, landing, and disarming. See the
[simulator guide](docs/simulation.md#running-the-sim) for the Gazebo GUI.

## Guides

- [Simulator setup and CLI reference](docs/simulation.md)
- [RGB camera and range finder configuration](docs/cameras-and-range.md)
- [Forward depth camera and sensor noise](docs/depth-camera.md)
- [ROS packages and flight architecture](docs/architecture.md)
- [MarginNav planner and obstacle course](docs/margin-nav.md)
- [MarginNav preprint](docs/paper/marginnav.pdf) and [source and data](docs/paper/)
