#include "swathline_mission/fsm.hpp"

void FSM::handle_state_return() {
  const Waypoint home = {0.0, 0.0, return_altitude_};
  bool reached_home;
  if (avoidance_enabled_) {
    publish_offboard_control_mode(ControlMode::VELOCITY);
    reached_home = follow_avoidance_target(home, acceptance_radius_);
  } else {
    publish_trajectory_setpoint(home, heading_to(home, current_x_, current_y_));
    publish_offboard_control_mode();
    reached_home = reached_waypoint(home);
  }

  if (reached_home) {
    RCLCPP_INFO(this->get_logger(), "Reached home. Landing.");
    current_state_ = State::LANDING;
    return;
  }
}
