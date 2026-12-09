#include <gtest/gtest.h>

#include <stdexcept>

#include "margin_nav/lawnmower.hpp"
#include "margin_nav/path_follower.hpp"

TEST(Lawnmower, CoversRectangleAlongItsLongAxis) {
  Area area{{{0, 0}, {20, 0}, {20, 20}, {0, 20}}};
  const auto path = generate_lawnmower(area, 4.0, 10.0);
  ASSERT_EQ(path.size(), 12u);
  EXPECT_NEAR(path.front().x, 0.0, 1e-9);
  EXPECT_NEAR(path[1].x, 20.0, 1e-9);
  EXPECT_NEAR(path[2].y - path[1].y, 4.0, 1e-9);
}

TEST(Lawnmower, CoversBothBoundariesOfEastWestRectangle) {
  const Area area{{{-6, 2}, {-6, 32}, {6, 32}, {6, 2}}};
  const auto path = generate_lawnmower(area, 4.0, 1.5);
  ASSERT_EQ(path.size(), 8u);
  const double north[] = {6, 2, -2, -6};
  for (size_t leg = 0; leg < 4; ++leg) {
    EXPECT_DOUBLE_EQ(path[2 * leg].x, north[leg]);
    EXPECT_DOUBLE_EQ(path[2 * leg + 1].x, north[leg]);
    EXPECT_DOUBLE_EQ(path[2 * leg].y, leg % 2 == 0 ? 2 : 32);
    EXPECT_DOUBLE_EQ(path[2 * leg + 1].y, leg % 2 == 0 ? 32 : 2);
  }
}

TEST(Lawnmower, SplitsConcaveSweepLinesIntoInteriorIntervals) {
  Area area{{{0, 0}, {20, 0}, {20, 10}, {13, 10}, {13, 3}, {7, 3}, {7, 10}, {0, 10}}};
  const auto path = generate_lawnmower(area, 2.0, 5.0);
  ASSERT_FALSE(path.empty());
  for (const auto& p : path) {
    const bool inside = (p.x >= 0 && p.x <= 20 && p.y >= 0 && p.y <= 3) ||
                        (p.x >= 0 && p.x <= 7 && p.y >= 3 && p.y <= 10) ||
                        (p.x >= 13 && p.x <= 20 && p.y >= 3 && p.y <= 10);
    EXPECT_TRUE(inside);
  }
  EXPECT_GT(
      path.size(), 12u);  // Multiple disjoint intervals are emitted on at least one scan line.
}

TEST(Lawnmower, RejectsInvalidGeometryAndMissionParameters) {
  Area good{{{0, 0}, {4, 0}, {4, 4}, {0, 4}}};
  EXPECT_TRUE(validate_search_area(good, 1.0, 2.0).empty());
  EXPECT_FALSE(validate_search_area(good, 0.0, 2.0).empty());
  EXPECT_FALSE(validate_search_area(good, 1.0, INFINITY).empty());
  EXPECT_FALSE(validate_search_area(Area{{{0, 0}, {1, 1}}}, 1.0, 2.0).empty());
  EXPECT_FALSE(validate_search_area(Area{{{0, 0}, {1, 0}, {2, 0}}}, 1.0, 2.0).empty());
  EXPECT_FALSE(validate_search_area(Area{{{0, 0}, {2, 2}, {0, 2}, {2, 0}}}, 1.0, 2.0).empty());
  EXPECT_TRUE(validate_search_area(
                  Area{{{1e9, 1e9}, {1e9 + 4, 1e9}, {1e9 + 4, 1e9 + 4}, {1e9, 1e9 + 4}}}, 1.0, 2.0)
                  .empty());
  EXPECT_THROW(generate_lawnmower(good, -1.0, 2.0), std::invalid_argument);
}

TEST(PathFollower, HeadingToHomeFollowsDirectionOfTravel) {
  const Waypoint home{0.0, 0.0, 10.0};
  EXPECT_NEAR(heading_to(home, 3.0f, 4.0f), std::atan2(-4.0f, -3.0f), 1e-6);
  EXPECT_NEAR(heading_to(home, 0.0f, -2.0f), static_cast<float>(M_PI_2), 1e-6);
}
