#pragma once
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>

#include "margin_nav/lawnmower.hpp"
#include "margin_nav/local_planner.hpp"
#include "margin_nav/path_follower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "swathline_interfaces/srv/start_search.hpp"

enum class State : std::uint8_t { DISARMED, ARMING, TAKEOFF, SEARCH, RETURN, LANDING, ABORTING };
enum class ControlMode : std::uint8_t { POSITION, VELOCITY };

class FSM : public rclcpp::Node {
public:
  FSM();

private:
  void load_parameters();
  void fsm_loop();
  void publish_vehicle_command(
      uint16_t command, float param1 = 0.0f, float param2 = 0.0f, float param4 = 0.0f,
      float param5 = 0.0f, float param6 = 0.0f, float param7 = 0.0f);
  void publish_offboard_control_mode(ControlMode mode = ControlMode::POSITION);
  void publish_trajectory_setpoint(const Waypoint& target, float yaw);
  void publish_velocity_setpoint(
      const VelocityCmd& cmd, const margin_nav::NedVector& acceleration = {});
  void initialize_avoidance();
  void reset_avoidance_inputs();
  void record_odometry(const px4_msgs::msg::VehicleOdometry& msg);
  void update_obstacles();
  bool follow_avoidance_target(const Waypoint& target, double tolerance);
  bool local_position_fresh() const;
  bool reached_waypoint(const Waypoint& target) const;

  void handle_state_disarmed();
  void handle_state_arming();
  void handle_state_takeoff();
  void handle_state_search();
  void handle_state_return();
  void handle_state_land();
  void publish_search_result(bool succeeded);

  void vehicle_status_callback(const px4_msgs::msg::VehicleStatus::ConstSharedPtr& msg);
  void vehicle_local_position_callback(
      const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr& msg);

  void start_search_callback(
      const std::shared_ptr<swathline_interfaces::srv::StartSearch::Request> req,
      std::shared_ptr<swathline_interfaces::srv::StartSearch::Response> res);
  // Parameters
  int loop_period_ms_{100};
  double disarm_settle_time_{2.0};
  double acceptance_radius_{1.5};
  double local_position_timeout_{0.2};
  double return_altitude_{10.0};
  FollowerParams follower_params_;

  // Shared variables
  State current_state_{State::DISARMED};
  uint8_t arming_state_{px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED};
  uint8_t nav_state_{px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MANUAL};
  bool landed_{false};
  float current_x_{0.0f};
  float current_y_{0.0f};
  float current_altitude_{0.0f};
  float ref_alt_{0.0f};
  rclcpp::Time last_local_position_time_;
  bool mission_pending_{false};
  Area search_area_;
  double search_swath_{5.0};
  double mission_altitude_{10.0};

  // Gazebo acquisition time is independent of the PX4 command clock.
  struct TimedOdometry {
    int64_t stamp_ns;
    margin_nav::NedVector position;
    margin_nav::NedVector velocity;
    tf2::Quaternion attitude;
  };
  margin_nav::LocalPlannerLimits avoidance_limits_;
  bool avoidance_enabled_{false};
  int64_t sim_time_ns_{0};
  std::chrono::steady_clock::time_point clock_received_;
  std::deque<TimedOdometry> odometry_;
  uint8_t odometry_reset_counter_{0};
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_cloud_;
  int64_t cloud_stamp_ns_{0};
  std::vector<margin_nav::NedVector> obstacles_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

  // Search state
  std::vector<Waypoint> search_path_;
  size_t search_waypoint_idx_{0};

  bool disarm_settle_started_{false};
  rclcpp::Time disarm_settle_start_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr search_result_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;

  rclcpp::Service<swathline_interfaces::srv::StartSearch>::SharedPtr start_search_srv_;
};
