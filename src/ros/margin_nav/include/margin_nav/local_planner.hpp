#pragma once

#include <array>
#include <vector>

namespace margin_nav {

// All positions, velocities, and obstacle points use the same local NED frame in SI units.
struct NedVector {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct LocalPlannerLimits {
  double clearance{0.75};
  double max_speed{3.0};
  double max_acceleration{2.0};
  double max_cloud_age{0.25};
};

struct MotionPhase {
  NedVector acceleration;
  double duration{0.0};
};

enum class LocalPlanStatus { advance, hold };

struct LocalPlan {
  LocalPlanStatus status{LocalPlanStatus::hold};
  NedVector position;
  NedVector velocity;
  // Integrate each constant acceleration in order. Every nonempty plan ends at rest.
  std::array<MotionPhase, 3> phases{};
  bool brake_clearance_verified{false};
};

// Cloud age is now minus acquisition time in seconds. A fresh empty cloud is valid.
// The target sets horizontal intent. No candidate intentionally climbs or descends.
// A hold requests braking. Check brake_clearance_verified before relying on clearance.
// Invalid measured position, velocity, or limits return hold with no executable phases.
LocalPlan plan_local_route(
    const NedVector& position, const NedVector& velocity, const NedVector& target,
    const std::vector<NedVector>& obstacles, double cloud_age,
    const LocalPlannerLimits& limits = {});

// Check the observed clearance along a vertical adjustment at the current XY.
bool altitude_adjustment_clear(
    const NedVector& position, double target_z, const std::vector<NedVector>& obstacles,
    const LocalPlannerLimits& limits);

}  // namespace margin_nav
