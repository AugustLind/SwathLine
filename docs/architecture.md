# SwathLine architecture

The ROS 2 mission node arms the vehicle, takes off, flies a polygon coverage path, returns home, and lands. The flow below shows how the mission request reaches the planner and simulator.

```mermaid
flowchart LR
    Mission[StartSearch mission request] --> FSM[ROS 2 flight state machine]
    FSM -->|uses| Nav[Coverage planner, path follower, and MarginNav]
    FSM <--> Bridge[Micro XRCE-DDS Agent]
    Bridge <--> PX4[PX4 SITL]
    PX4 <--> Gazebo[Gazebo world and sensors]
```

## Packages

* [`src/ros/swathline_mission`](../src/ros/swathline_mission/README.md): the flight state machine node that talks to PX4.
* [MarginNav (`margin_nav`)](../src/ros/margin_nav/README.md): local obstacle avoidance, lawnmower coverage path generation, and velocity path following.
* [`src/ros/swathline_interfaces`](../src/ros/swathline_interfaces/): custom interfaces, currently the `StartSearch` service.
* [`src/ros/swathline_bringup`](../src/ros/swathline_bringup/): `swathline.launch.py`, which starts the drone nodes with their parameters.
