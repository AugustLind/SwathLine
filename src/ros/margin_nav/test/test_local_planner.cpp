#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "margin_nav/local_planner.hpp"

namespace margin_nav {
namespace {

TEST(LocalPlanner, AltitudeAdjustmentRequiresClearanceAlongTheEntireColumn) {
  EXPECT_FALSE(altitude_adjustment_clear({}, -5, {{0.3, 0, -2.5}}, {}));
  EXPECT_TRUE(altitude_adjustment_clear({}, -5, {{1.0, 0, -2.5}, {0, 0, -6}}, {}));
}

TEST(LocalPlanner, ClearRouteTravelsTowardTargetAndStopsWithoutOvershooting) {
  const auto plan = plan_local_route({}, {}, {2, 0, 0}, {}, 0);
  ASSERT_EQ(plan.status, LocalPlanStatus::advance);

  double x = 0;
  double vx = 0;
  for (const auto& phase : plan.phases) {
    x += phase.duration * (vx + 0.5 * phase.acceleration.x * phase.duration);
    vx += phase.acceleration.x * phase.duration;
    EXPECT_NEAR(phase.acceleration.y, 0, 1e-9);
  }
  EXPECT_GT(x, 1.0);
  EXPECT_LE(x, 2.0 + 1e-9);
  EXPECT_NEAR(vx, 0, 1e-9);
}

// Independently integrate the returned motion and sample the entire trajectory.
NedVector check_trajectory(
    const LocalPlan& plan, const std::vector<NedVector>& points, const LocalPlannerLimits& limits) {
  auto p = plan.position;
  auto v = plan.velocity;
  for (const auto& phase : plan.phases) {
    const auto& a = phase.acceleration;
    EXPECT_LE(std::hypot(a.x, a.y, a.z), limits.max_acceleration + 1e-9);
    EXPECT_GE(phase.duration, 0);
    for (int i = 0; i <= 100; ++i) {
      const double t = phase.duration * i / 100;
      const NedVector sample{
          p.x + t * (v.x + 0.5 * t * a.x), p.y + t * (v.y + 0.5 * t * a.y),
          p.z + t * (v.z + 0.5 * t * a.z)};
      EXPECT_LE(std::hypot(v.x + t * a.x, v.y + t * a.y, v.z + t * a.z), limits.max_speed + 1e-9);
      for (const auto& obstacle : points) {
        EXPECT_GT(
            std::hypot(sample.x - obstacle.x, sample.y - obstacle.y, sample.z - obstacle.z),
            limits.clearance);
      }
      if (i == 100) {
        p = sample;
      }
    }
    v.x += phase.duration * a.x;
    v.y += phase.duration * a.y;
    v.z += phase.duration * a.z;
  }
  EXPECT_NEAR(std::hypot(v.x, v.y, v.z), 0, 1e-9);
  return p;
}

TEST(LocalPlanner, RoutesPastFixedObstacleWithClearanceAndBoundedMotion) {
  const NedVector position{10, -5, -2};
  const NedVector velocity{0.8, 0, 0.2};
  const std::vector<NedVector> points{{12, -5.2, -2}, {12, -5, -2}, {12, -4.8, -2}};
  const LocalPlannerLimits limits{0.75, 2.5, 1.5, 0.25};
  const auto plan = plan_local_route(position, velocity, {20, -5, -2}, points, 0, limits);
  ASSERT_EQ(plan.status, LocalPlanStatus::advance);
  const auto stop = check_trajectory(plan, points, limits);
  EXPECT_GT(stop.x, 12.0);
  EXPECT_GT(std::abs(stop.y - position.y), limits.clearance);
}

TEST(LocalPlanner, TradesSmallProgressLossForGreaterBrakingClearance) {
  for (const double side : {-1.0, 1.0}) {
    const std::vector<NedVector> points{{6, side * 0.9, 0}};
    const auto plan = plan_local_route({}, {}, {20, 0, 0}, points, 0);
    ASSERT_EQ(plan.status, LocalPlanStatus::advance);
    const auto stop = check_trajectory(plan, points, {});
    // The straight stop at x=7.5 clears the obstacle by 0.9 m. Prefer the other
    // side while retaining at least 90 percent of its 7.5 m of progress.
    EXPECT_LT(side * stop.y, -1.0);
    EXPECT_GE(20 - std::hypot(20 - stop.x, stop.y), 0.9 * 7.5);
  }
}

TEST(LocalPlanner, ChecksTheSpaceBetweenTrajectoryEndpoints) {
  const std::vector<NedVector> points{{0.85, 0, 0}};
  const LocalPlannerLimits limits{0.15, 3, 2, 0.25};
  const auto plan = plan_local_route({}, {}, {8, 0, 0}, points, 0, limits);
  ASSERT_EQ(plan.status, LocalPlanStatus::advance);
  EXPECT_GT(check_trajectory(plan, points, limits).x, 0.85);
}

TEST(LocalPlanner, RefinesHeadingsWhenTheCoarsePassMissesAGap) {
  const double heading = 0.1308996938995747;  // 7.5 degrees
  const double x = std::cos(heading);
  const double y = std::sin(heading);
  const std::vector<NedVector> points{
      {0.5 * x - 0.76 * y, 0.5 * y + 0.76 * x, 0}, {0.5 * x + 0.76 * y, 0.5 * y - 0.76 * x, 0}};
  const auto plan = plan_local_route({}, {}, {10, 0, 0}, points, 0);
  ASSERT_EQ(plan.status, LocalPlanStatus::advance);
  EXPECT_GT(check_trajectory(plan, points, {}).x, 0.5);
}

TEST(LocalPlanner, HoldsBeforeAWallWhenNoCandidateCanMakeProgress) {
  const LocalPlannerLimits limits{0.75, 2.5, 2, 0.25};
  const std::vector<NedVector> points{{0.751, 0, 0}, {0.751, 0.5, 0}, {0.751, -0.5, 0}};
  const auto plan = plan_local_route({}, {}, {8, 0, 0}, points, 0, limits);
  ASSERT_EQ(plan.status, LocalPlanStatus::hold);
  const auto stop = check_trajectory(plan, points, limits);
  EXPECT_TRUE(plan.brake_clearance_verified);
  EXPECT_NEAR(stop.x, 0, 1e-9);
  EXPECT_NEAR(stop.y, 0, 1e-9);
}

TEST(LocalPlanner, StaleFutureOrInvalidCloudCannotAuthorizeMotion) {
  for (const double age : {0.251, -0.001, std::nan("")}) {
    const auto plan = plan_local_route({}, {1, 0, 0}, {8, 0, 0}, {}, age);
    ASSERT_EQ(plan.status, LocalPlanStatus::hold);
    EXPECT_FALSE(plan.brake_clearance_verified);
    EXPECT_NEAR(check_trajectory(plan, {}, {}).x, 0.25, 1e-9);
  }

  const auto plan = plan_local_route({}, {}, {8, 0, 0}, {{std::nan(""), 0, 0}}, 0);
  EXPECT_EQ(plan.status, LocalPlanStatus::hold);
  EXPECT_FALSE(plan.brake_clearance_verified);
}

TEST(LocalPlanner, HoldReportsWhenEvenTheBrakeViolatesClearance) {
  const auto plan = plan_local_route({}, {1, 0, 0}, {8, 0, 0}, {{0.9, 0, 0}}, 0);
  ASSERT_EQ(plan.status, LocalPlanStatus::hold);
  EXPECT_FALSE(plan.brake_clearance_verified);
  EXPECT_NEAR(check_trajectory(plan, {}, {}).x, 0.25, 1e-9);
}

}  // namespace
}  // namespace margin_nav
