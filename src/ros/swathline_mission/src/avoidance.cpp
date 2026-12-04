#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

#include "swathline_mission/fsm.hpp"

namespace {
using margin_nav::NedVector;
using Odometry = px4_msgs::msg::VehicleOdometry;
using Cloud = sensor_msgs::msg::PointCloud2;

constexpr int64_t kPoseToleranceNs = 50'000'000;
constexpr double kMaxHeadingError = 0.30;

bool finite(const NedVector& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

int64_t nanoseconds(const builtin_interfaces::msg::Time& stamp) {
  return int64_t{stamp.sec} * 1'000'000'000 + stamp.nanosec;
}

bool xyz_cloud(const Cloud& cloud) {
  // depth_obstacles publishes packed, native little-endian XYZ float32.
  if (cloud.header.frame_id != "camera_link" || cloud.is_bigendian ||
      cloud.point_step != 3 * sizeof(float) || cloud.height != 1 ||
      size_t{cloud.width} * cloud.point_step != cloud.row_step ||
      cloud.data.size() != cloud.row_step || cloud.fields.size() != 3) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    const auto& field = cloud.fields[i];
    if (field.name != std::string(1, "xyz"[i]) || field.offset != i * sizeof(float) ||
        field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1) {
      return false;
    }
  }
  return true;
}

NedVector velocity_at(const margin_nav::LocalPlan& plan, double seconds) {
  NedVector velocity = plan.velocity;
  for (const auto& phase : plan.phases) {
    const double step = std::min(seconds, phase.duration);
    velocity.x += step * phase.acceleration.x;
    velocity.y += step * phase.acceleration.y;
    velocity.z += step * phase.acceleration.z;
    seconds -= step;
    if (seconds <= 0.0) {
      break;
    }
  }
  return velocity;
}
}  // namespace

void FSM::initialize_avoidance() {
  avoidance_enabled_ = declare_parameter("avoidance_enabled", false);
  if (!avoidance_enabled_) {
    return;
  }
  const double voxel_size = declare_parameter("obstacle_voxel_size", 0.0);
  if (voxel_size != 0.0 && !(voxel_size >= 0.01 && voxel_size <= 1.0)) {
    throw std::invalid_argument("obstacle_voxel_size must be zero or between 0.01 and 1 m");
  }
  avoidance_limits_.clearance += voxel_size * std::sqrt(3.0) / 2.0;
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);
  clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", qos, [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
        const auto stamp = nanoseconds(msg->clock);
        if (stamp < sim_time_ns_) {
          reset_avoidance_inputs();
        }
        if (stamp != sim_time_ns_) {
          clock_received_ = std::chrono::steady_clock::now();
        }
        sim_time_ns_ = stamp;
      });
  odometry_sub_ = create_subscription<Odometry>(
      "/fmu/out/vehicle_odometry", qos,
      [this](Odometry::ConstSharedPtr msg) { record_odometry(*msg); });
  cloud_sub_ = create_subscription<Cloud>(
      "/camera/depth/obstacles", qos,
      [this](Cloud::ConstSharedPtr msg) { pending_cloud_ = std::move(msg); });
}

void FSM::reset_avoidance_inputs() {
  odometry_.clear();
  pending_cloud_.reset();
  cloud_stamp_ns_ = 0;
}

void FSM::record_odometry(const Odometry& msg) {
  const NedVector position{msg.position[0], msg.position[1], msg.position[2]};
  const NedVector velocity{msg.velocity[0], msg.velocity[1], msg.velocity[2]};
  tf2::Quaternion attitude(msg.q[1], msg.q[2], msg.q[3], msg.q[0]);
  if (msg.reset_counter != odometry_reset_counter_) {
    reset_avoidance_inputs();
    odometry_reset_counter_ = msg.reset_counter;
  }
  if (sim_time_ns_ <= 0 || msg.pose_frame != Odometry::POSE_FRAME_NED ||
      msg.velocity_frame != Odometry::VELOCITY_FRAME_NED || !finite(position) ||
      !finite(velocity) || !(std::abs(attitude.length2() - 1.0) < 0.01)) {
    reset_avoidance_inputs();
    return;
  }
  // DDS may shift PX4 timestamps into host time. Their difference is estimator lag.
  const auto lag_us =
      msg.timestamp >= msg.timestamp_sample ? msg.timestamp - msg.timestamp_sample : 0;
  if (lag_us > 100'000) {
    return;
  }
  const auto stamp = sim_time_ns_ - static_cast<int64_t>(lag_us) * 1000;
  while (!odometry_.empty() && odometry_.front().stamp_ns < sim_time_ns_ - 500'000'000) {
    odometry_.pop_front();
  }
  odometry_.push_back({stamp, position, velocity, attitude.normalized()});
}

void FSM::update_obstacles() {
  if (!pending_cloud_ || odometry_.empty()) {
    return;
  }
  const auto stamp = nanoseconds(pending_cloud_->header.stamp);
  if (stamp > sim_time_ns_ || stamp > odometry_.back().stamp_ns + kPoseToleranceNs) {
    return;
  }
  const auto cloud = std::move(pending_cloud_);
  if (stamp <= cloud_stamp_ns_) {
    return;
  }
  cloud_stamp_ns_ = 0;
  if (stamp <= 0 || (sim_time_ns_ - stamp) * 1e-9 > avoidance_limits_.max_cloud_age ||
      !xyz_cloud(*cloud)) {
    return;
  }
  const auto pose =
      std::min_element(odometry_.begin(), odometry_.end(), [stamp](const auto& a, const auto& b) {
        return std::abs(a.stamp_ns - stamp) < std::abs(b.stamp_ns - stamp);
      });
  if (std::abs(pose->stamp_ns - stamp) > kPoseToleranceNs) {
    RCLCPP_DEBUG(get_logger(), "Depth frame has no matching odometry.");
    return;
  }
  cloud_stamp_ns_ = 0;
  obstacles_.clear();
  // OakD-Lite depth sensor origin relative to x500 base_link, expressed in body FRD.
  const tf2::Vector3 camera_offset(0.13233, 0.0, -0.26078);
  const tf2::Matrix3x3 body_to_ned(pose->attitude);
  for (size_t offset = 0; offset < cloud->data.size(); offset += cloud->point_step) {
    float xyz[3];
    std::memcpy(xyz, cloud->data.data() + offset, sizeof(xyz));
    if (!finite({xyz[0], xyz[1], xyz[2]})) {
      return;
    }
    const auto p = body_to_ned * (camera_offset + tf2::Vector3(xyz[0], -xyz[1], -xyz[2]));
    obstacles_.push_back(
        {pose->position.x + p.x(), pose->position.y + p.y(), pose->position.z + p.z()});
  }
  cloud_stamp_ns_ = stamp;
}

bool FSM::follow_avoidance_target(const Waypoint& target, double tolerance) {
  update_obstacles();
  VelocityCmd cmd{0.0f, 0.0f, 0.0f, NAN, false};
  const bool fresh_odometry =
      !odometry_.empty() &&
      (sim_time_ns_ - odometry_.back().stamp_ns) * 1e-9 < local_position_timeout_ &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() - clock_received_).count() <
          local_position_timeout_;
  // The obstacle-course report consumes the per-update avoidance debug messages.
  if (!fresh_odometry) {
    RCLCPP_DEBUG(get_logger(), "Avoidance hold sample: stale_odometry");
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Avoidance holding: simulator clock or odometry stale.");
    publish_velocity_setpoint(cmd);
    return false;
  }

  const auto& pose = odometry_.back();
  const double age = cloud_stamp_ns_ > 0 ? (sim_time_ns_ - cloud_stamp_ns_) * 1e-9
                                         : std::numeric_limits<double>::infinity();
  if (age < 0.0 || age > avoidance_limits_.max_cloud_age) {
    RCLCPP_DEBUG(get_logger(), "Avoidance hold sample: stale_depth");
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Avoidance holding: no fresh depth matched to odometry.");
    publish_velocity_setpoint(cmd);
    return false;
  }
  const double distance = std::hypot(target.x - pose.position.x, target.y - pose.position.y);
  const double altitude_error = -target.z - pose.position.z;
  const bool at_target = distance <= tolerance;
  const bool altitude_reached = std::abs(altitude_error) <= follower_params_.altitude_tolerance;
  const auto forward = tf2::quatRotate(pose.attitude, tf2::Vector3(1, 0, 0));
  const double heading = std::atan2(forward.y(), forward.x());
  const double goal_heading = std::atan2(target.y - pose.position.y, target.x - pose.position.x);
  const double yaw_error =
      std::atan2(std::sin(goal_heading - heading), std::cos(goal_heading - heading));
  if (!at_target) {
    cmd.yaw = static_cast<float>(goal_heading);
  }
  const NedVector hold_target = pose.position;
  const NedVector mission_target{target.x, target.y, -target.z};
  const bool aligned = std::abs(yaw_error) <= kMaxHeadingError;
  const auto plan_start = std::chrono::steady_clock::now();
  const auto plan = margin_nav::plan_local_route(
      pose.position, pose.velocity, !at_target && aligned ? mission_target : hold_target,
      obstacles_, age, avoidance_limits_);
  const auto planning_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - plan_start)
          .count();
  RCLCPP_DEBUG(
      get_logger(),
      "Avoidance %s: target=(%.2f, %.2f), points=%zu, depth_age=%.3fs, planning=%.3fms",
      plan.status == margin_nav::LocalPlanStatus::advance ? "advance" : "hold", target.x, target.y,
      obstacles_.size(), age, planning_ms);
  NedVector acceleration;
  if (at_target && plan.brake_clearance_verified &&
      std::hypot(pose.velocity.x, pose.velocity.y) <= 0.2) {
    cmd.segment_done = altitude_reached;
    if (!altitude_reached && margin_nav::altitude_adjustment_clear(
                                 pose.position, mission_target.z, obstacles_, avoidance_limits_)) {
      cmd.vz = std::clamp(
          follower_params_.altitude_gain * static_cast<float>(altitude_error),
          -follower_params_.max_vertical_speed, follower_params_.max_vertical_speed);
    }
  } else if (plan.status == margin_nav::LocalPlanStatus::advance || plan.brake_clearance_verified) {
    const double step = loop_period_ms_ * 1e-3;
    const auto velocity = velocity_at(plan, step);
    acceleration = {
        (velocity.x - plan.velocity.x) / step, (velocity.y - plan.velocity.y) / step,
        (velocity.z - plan.velocity.z) / step};
    cmd.vx = static_cast<float>(velocity.x);
    cmd.vy = static_cast<float>(velocity.y);
    cmd.vz = static_cast<float>(velocity.z);
  }
  publish_velocity_setpoint(cmd, acceleration);
  return cmd.segment_done;
}
