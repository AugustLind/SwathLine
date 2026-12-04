#include "swathline_mission/fsm.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <utility>

FSM::FSM() : Node("swathline_mission_node") {
  load_parameters();

  cmd_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
  offboard_control_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
  trajectory_setpoint_pub_ =
      this->create_publisher<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1", qos,
      std::bind(&FSM::vehicle_status_callback, this, std::placeholders::_1));
  vehicle_local_position_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", qos,
      std::bind(&FSM::vehicle_local_position_callback, this, std::placeholders::_1));

  land_detected_sub_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", qos,
      [this](const px4_msgs::msg::VehicleLandDetected& msg) { landed_ = msg.landed; });
  search_result_pub_ = this->create_publisher<std_msgs::msg::Bool>("~/search_result", 10);

  initialize_avoidance();

  start_search_srv_ = this->create_service<swathline_interfaces::srv::StartSearch>(
      "~/start_search",
      std::bind(&FSM::start_search_callback, this, std::placeholders::_1, std::placeholders::_2));

  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(loop_period_ms_), std::bind(&FSM::fsm_loop, this));
}

void FSM::load_parameters() {
  loop_period_ms_ = static_cast<int>(declare_parameter("loop_period_ms", loop_period_ms_));
  disarm_settle_time_ = declare_parameter("disarm_settle_time", disarm_settle_time_);
  acceptance_radius_ = declare_parameter("acceptance_radius", acceptance_radius_);
  local_position_timeout_ = declare_parameter("local_position_timeout", local_position_timeout_);
  return_altitude_ = declare_parameter("return_altitude", return_altitude_);

  auto declare_follower = [this](const std::string& name, float& value) {
    value = static_cast<float>(declare_parameter("follower." + name, static_cast<double>(value)));
  };
  declare_follower("cruise_speed", follower_params_.cruise_speed);
  declare_follower("max_speed", follower_params_.max_speed);
  declare_follower("max_vertical_speed", follower_params_.max_vertical_speed);
  declare_follower("cross_track_gain", follower_params_.cross_track_gain);
  declare_follower("altitude_gain", follower_params_.altitude_gain);
  declare_follower("slowdown_dist", follower_params_.slowdown_dist);
  declare_follower("min_speed_ratio", follower_params_.min_speed_ratio);
  declare_follower("done_dist", follower_params_.done_dist);
  declare_follower("lateral_tolerance", follower_params_.lateral_tolerance);
  declare_follower("altitude_tolerance", follower_params_.altitude_tolerance);
}

void FSM::fsm_loop() {
  switch (current_state_) {
    case State::DISARMED:
      handle_state_disarmed();
      break;
    case State::ARMING:
      handle_state_arming();
      break;
    case State::TAKEOFF:
      handle_state_takeoff();
      break;
    case State::SEARCH:
      handle_state_search();
      break;
    case State::RETURN:
      handle_state_return();
      break;
    case State::LANDING:
      handle_state_land();
      break;
    case State::ABORTING:
      if (arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED) {
        current_state_ = State::DISARMED;
      }
      break;
  }
}

void FSM::publish_vehicle_command(
    uint16_t command, float param1, float param2, float param4, float param5, float param6,
    float param7) {
  px4_msgs::msg::VehicleCommand msg{};
  msg.param1 = param1;
  msg.param2 = param2;
  msg.param4 = param4;
  msg.param5 = param5;
  msg.param6 = param6;
  msg.param7 = param7;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  cmd_pub_->publish(msg);
}

void FSM::vehicle_status_callback(const px4_msgs::msg::VehicleStatus::ConstSharedPtr& msg) {
  arming_state_ = msg->arming_state;
  nav_state_ = msg->nav_state;

  using Status = px4_msgs::msg::VehicleStatus;
  const bool before_landing = current_state_ == State::TAKEOFF || current_state_ == State::SEARCH ||
                              current_state_ == State::RETURN;
  const bool unexpected_landing =
      before_landing && (nav_state_ == Status::NAVIGATION_STATE_AUTO_LAND ||
                         arming_state_ == Status::ARMING_STATE_DISARMED);
  const bool active =
      before_landing || current_state_ == State::ARMING || current_state_ == State::LANDING;
  if (unexpected_landing || (msg->failsafe && active)) {
    RCLCPP_WARN(this->get_logger(), "Search mission aborted by PX4.");
    mission_pending_ = false;
    search_path_.clear();
    current_state_ = State::ABORTING;
    publish_search_result(false);
  }
}

void FSM::publish_search_result(bool succeeded) {
  std_msgs::msg::Bool result;
  result.data = succeeded;
  search_result_pub_->publish(result);
}

void FSM::vehicle_local_position_callback(
    const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr& msg) {
  current_x_ = msg->x;
  current_y_ = msg->y;
  current_altitude_ = msg->z;
  ref_alt_ = msg->ref_alt;
  last_local_position_time_ = this->get_clock()->now();
}

void FSM::publish_offboard_control_mode(ControlMode mode) {
  px4_msgs::msg::OffboardControlMode msg{};
  msg.position = mode == ControlMode::POSITION;
  msg.velocity = mode == ControlMode::VELOCITY;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  offboard_control_mode_pub_->publish(msg);
}

void FSM::publish_trajectory_setpoint(const Waypoint& target, float yaw) {
  px4_msgs::msg::TrajectorySetpoint msg{};
  msg.position = {
      static_cast<float>(target.x), static_cast<float>(target.y), static_cast<float>(-target.z)};
  msg.yaw = yaw;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_pub_->publish(msg);
}

void FSM::publish_velocity_setpoint(
    const VelocityCmd& cmd, const margin_nav::NedVector& acceleration) {
  constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
  px4_msgs::msg::TrajectorySetpoint msg{};
  msg.position = {kNan, kNan, kNan};
  msg.velocity = {cmd.vx, cmd.vy, cmd.vz};
  msg.acceleration = {
      static_cast<float>(acceleration.x), static_cast<float>(acceleration.y),
      static_cast<float>(acceleration.z)};
  msg.yaw = cmd.yaw;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_pub_->publish(msg);
}

bool FSM::local_position_fresh() const {
  if (last_local_position_time_.nanoseconds() == 0) {
    return false;
  }
  return (this->get_clock()->now() - last_local_position_time_).seconds() < local_position_timeout_;
}

bool FSM::reached_waypoint(const Waypoint& target) const {
  float dx = current_x_ - static_cast<float>(target.x);
  float dy = current_y_ - static_cast<float>(target.y);
  float dz = current_altitude_ - static_cast<float>(-target.z);
  return std::sqrt(dx * dx + dy * dy + dz * dz) < acceptance_radius_;
}

void FSM::start_search_callback(
    const std::shared_ptr<swathline_interfaces::srv::StartSearch::Request> req,
    std::shared_ptr<swathline_interfaces::srv::StartSearch::Response> res) {
  if (current_state_ != State::DISARMED || mission_pending_) {
    res->accepted = false;
    res->message = "Busy: mission already running or pending.";
    return;
  }

  Area requested_area;
  requested_area.corners.reserve(req->corners.size());
  for (const auto& c : req->corners) {
    requested_area.corners.push_back({c.x, c.y});
  }
  const std::string error = validate_search_area(requested_area, req->swath_width, req->altitude);
  if (!error.empty()) {
    res->accepted = false;
    res->message = error;
    return;
  }
  search_area_ = std::move(requested_area);
  search_swath_ = req->swath_width;
  mission_altitude_ = req->altitude;
  mission_pending_ = true;

  res->accepted = true;
  res->message = "Search mission accepted.";
  RCLCPP_INFO(this->get_logger(), "Search mission accepted.");
}
