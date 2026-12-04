#include "margin_nav/local_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <tuple>

namespace margin_nav {
namespace {

constexpr double coast_time = 1.0;
constexpr double progress_fraction = 0.9;
constexpr double progress_epsilon = 1e-6;
constexpr int steering_chords = 8;

NedVector operator+(const NedVector& a, const NedVector& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

NedVector operator-(const NedVector& a, const NedVector& b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

NedVector operator*(const NedVector& a, double scale) {
  return {a.x * scale, a.y * scale, a.z * scale};
}

double dot(const NedVector& a, const NedVector& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

double norm(const NedVector& a) {
  return std::hypot(std::hypot(a.x, a.y), a.z);
}

bool finite(const NedVector& a) {
  return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}

bool positive(double value) {
  return std::isfinite(value) && value > 0;
}

NedVector displacement(const NedVector& velocity, const MotionPhase& phase, double time) {
  return (velocity + phase.acceleration * (0.5 * time)) * time;
}

MotionPhase change_velocity(const NedVector& delta, double acceleration) {
  const double speed_change = norm(delta);
  if (speed_change == 0) {
    return {};
  }
  const NedVector direction{delta.x / speed_change, delta.y / speed_change, delta.z / speed_change};
  return {direction * acceleration, speed_change / acceleration};
}

double segment_distance_squared(
    const NedVector& point, const NedVector& start, const NedVector& end) {
  const auto line = end - start;
  const auto offset = point - start;
  const double length_squared = dot(line, line);
  const double fraction =
      length_squared > 0 ? std::clamp(dot(offset, line) / length_squared, 0.0, 1.0) : 0;
  const auto separation = offset - line * fraction;
  return dot(separation, separation);
}

// Points are sorted by x. The expanded segment bounds only skip points that cannot
// affect the search radius. The result can exceed that radius if all points are
// farther away, or be an upper bound if a rejection witness is found early.
double segment_clearance_squared(
    const std::vector<NedVector>& points, const NedVector& start, const NedVector& end,
    double search_radius, double reject_radius) {
  const double min_x = std::min(start.x, end.x) - search_radius;
  const double max_x = std::max(start.x, end.x) + search_radius;
  const double min_y = std::min(start.y, end.y) - search_radius;
  const double max_y = std::max(start.y, end.y) + search_radius;
  const double min_z = std::min(start.z, end.z) - search_radius;
  const double max_z = std::max(start.z, end.z) + search_radius;
  const double reject_squared = reject_radius * reject_radius;
  double minimum = std::numeric_limits<double>::infinity();
  auto point = std::lower_bound(
      points.begin(), points.end(), min_x, [](const auto& p, double x) { return p.x < x; });
  for (; point != points.end() && point->x <= max_x; ++point) {
    if (point->y >= min_y && point->y <= max_y && point->z >= min_z && point->z <= max_z) {
      minimum = std::min(minimum, segment_distance_squared(*point, start, end));
      if (minimum <= reject_squared) {
        break;
      }
    }
  }
  return minimum;
}

bool clears_segment(
    const std::vector<NedVector>& points, const NedVector& start, const NedVector& end,
    double radius) {
  return segment_clearance_squared(points, start, end, radius, radius) > radius * radius;
}

struct Candidate {
  std::array<MotionPhase, 3> phases;
  double progress;
  double braking_reserve_squared;
};

bool evaluate(
    const NedVector& initial, const NedVector& cruise, const NedVector& target,
    double target_distance, const std::vector<NedVector>& points, const LocalPlannerLimits& limits,
    Candidate& candidate) {
  const auto steer = change_velocity(cruise - initial, limits.max_acceleration);
  const auto brake = change_velocity(cruise * -1, limits.max_acceleration);
  const auto coast_start = displacement(initial, steer, steer.duration);
  const auto brake_start = coast_start + cruise * coast_time;
  const auto stop = brake_start + displacement(cruise, brake, brake.duration);
  const double progress = target_distance - std::hypot(target.x - stop.x, target.y - stop.y);
  if (progress <= progress_epsilon) {
    return false;
  }

  // A constant acceleration arc deviates from its chord by at most |a| * dt² / 8.
  const bool starting_at_rest = initial.x == 0 && initial.y == 0 && initial.z == 0;
  const int chords = starting_at_rest ? 1 : steering_chords;
  const double dt = steer.duration / chords;
  const double steer_radius =
      limits.clearance + (starting_at_rest ? 0 : norm(steer.acceleration) * dt * dt / 8);
  NedVector previous{};
  for (int i = 1; i <= chords && dt > 0; ++i) {
    const auto next = displacement(initial, steer, i * dt);
    if (!clears_segment(points, previous, next, steer_radius)) {
      return false;
    }
    previous = next;
  }
  if (!clears_segment(points, coast_start, brake_start, limits.clearance)) {
    return false;
  }

  // Cap the ranking benefit once the braking phase has one extra clearance radius.
  const double score_radius = 2 * limits.clearance;
  const double reserve =
      segment_clearance_squared(points, brake_start, stop, score_radius, limits.clearance);
  if (reserve <= limits.clearance * limits.clearance) {
    return false;
  }
  candidate = {
      {steer, MotionPhase{{}, coast_time}, brake},
      progress,
      std::min(reserve, score_radius * score_radius)};
  return true;
}

std::optional<std::array<MotionPhase, 3>> select_maneuver(
    const NedVector& velocity, const NedVector& goal, double distance,
    const std::vector<NedVector>& nearby, const LocalPlannerLimits& limits) {
  // From rest, accelerate, coast, then brake over at most the distance to the target.
  const double speed_for_goal =
      2 * distance /
      (coast_time + std::sqrt(coast_time * coast_time + 4 * distance / limits.max_acceleration));
  const double cruise_speed = std::min(limits.max_speed, speed_for_goal);
  const double goal_heading = std::atan2(goal.y, goal.x);
  constexpr double angle_step = 0.2617993877991494;  // 15 degrees
  constexpr int half_circle_steps = 12;
  std::vector<Candidate> candidates;
  double best_progress = 0;
  // Try the interleaved headings only when the first pass finds no way forward.
  for (const double offset : {0.0, 0.5}) {
    if (!candidates.empty()) {
      break;
    }
    for (int i = -half_circle_steps + 1; i <= half_circle_steps; ++i) {
      const double heading = goal_heading + (i + offset) * angle_step;
      const NedVector direction{std::cos(heading), std::sin(heading), 0};
      for (double speed_fraction : {1.0, 0.75, 0.5, 0.25}) {
        Candidate candidate{};
        if (evaluate(
                velocity, direction * (cruise_speed * speed_fraction), goal, distance, nearby,
                limits, candidate)) {
          best_progress = std::max(best_progress, candidate.progress);
          candidates.push_back(candidate);
        }
      }
    }
  }

  const Candidate* best = nullptr;
  for (const auto& candidate : candidates) {
    if (candidate.progress >= progress_fraction * best_progress &&
        (best == nullptr || std::tie(candidate.braking_reserve_squared, candidate.progress) >
                                std::tie(best->braking_reserve_squared, best->progress))) {
      best = &candidate;
    }
  }
  if (best == nullptr) {
    return std::nullopt;
  }
  return best->phases;
}

}  // namespace

LocalPlan plan_local_route(
    const NedVector& position, const NedVector& velocity, const NedVector& target,
    const std::vector<NedVector>& obstacles, double cloud_age, const LocalPlannerLimits& limits) {
  if (!finite(position) || !finite(velocity) || !positive(limits.clearance) ||
      !positive(limits.max_speed) || !positive(limits.max_acceleration) ||
      !positive(limits.max_cloud_age)) {
    return {};
  }

  const double initial_speed = norm(velocity);
  const double speed = std::max(initial_speed, limits.max_speed);
  // Upper bound for all steering, coast and braking motion, including the chord inflation.
  const double reach =
      3 * speed * speed / limits.max_acceleration + coast_time * speed + 2 * limits.clearance;
  if (!std::isfinite(reach * reach)) {
    return {};
  }
  const auto brake = change_velocity(velocity * -1, limits.max_acceleration);
  LocalPlan fallback{LocalPlanStatus::hold, position, velocity, {brake}};
  if (!std::isfinite(cloud_age) || cloud_age < 0 || cloud_age > limits.max_cloud_age) {
    return fallback;
  }

  std::vector<NedVector> nearby;
  for (const auto& obstacle : obstacles) {
    if (!finite(obstacle)) {
      return fallback;
    }
    const auto relative = obstacle - position;
    if (std::abs(relative.x) <= reach && std::abs(relative.y) <= reach &&
        std::abs(relative.z) <= reach) {
      nearby.push_back(relative);
    }
  }

  std::sort(nearby.begin(), nearby.end(), [](const auto& a, const auto& b) { return a.x < b.x; });
  fallback.brake_clearance_verified =
      clears_segment(nearby, {}, displacement(velocity, brake, brake.duration), limits.clearance);
  const auto goal = target - position;
  const double distance = std::hypot(goal.x, goal.y);
  if (!finite(target) || !std::isfinite(distance) || distance <= progress_epsilon ||
      initial_speed > limits.max_speed) {
    return fallback;
  }

  const auto phases = select_maneuver(velocity, goal, distance, nearby, limits);
  if (phases) {
    return {LocalPlanStatus::advance, position, velocity, *phases, true};
  }
  return fallback;
}

bool altitude_adjustment_clear(
    const NedVector& position, double target_z, const std::vector<NedVector>& obstacles,
    const LocalPlannerLimits& limits) {
  const NedVector end{position.x, position.y, target_z};
  if (!finite(position) || !finite(end) || !positive(limits.clearance)) {
    return false;
  }
  const double radius_squared = limits.clearance * limits.clearance;
  return std::all_of(obstacles.begin(), obstacles.end(), [&](const auto& point) {
    return finite(point) && segment_distance_squared(point, position, end) > radius_squared;
  });
}

}  // namespace margin_nav
