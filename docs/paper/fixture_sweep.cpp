#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

#include "margin_nav/local_planner.hpp"

int main() {
  using namespace margin_nav;
  std::cout << "point_north_m,point_east_m,advance,progress_m,braking_clearance_m,"
               "brake_north_m,brake_east_m,stop_north_m,stop_east_m\n"
            << std::setprecision(12);
  for (int north_step = 20; north_step <= 80; ++north_step) {
    for (int east_step = 0; east_step <= 30; ++east_step) {
      const double north = north_step / 10.0;
      const double east = east_step / 10.0;
      const auto plan = plan_local_route({}, {}, {20, 0, 0}, {{north, east, 0}}, 0);
      std::cout << north << ',' << east << ',';
      if (plan.status != LocalPlanStatus::advance) {
        std::cout << "0,,,,,,\n";
        continue;
      }

      NedVector position{}, velocity{}, brake_start{};
      for (const auto& phase : plan.phases) {
        brake_start = position;
        const double dt = phase.duration;
        position.x += dt * (velocity.x + 0.5 * dt * phase.acceleration.x);
        position.y += dt * (velocity.y + 0.5 * dt * phase.acceleration.y);
        velocity.x += dt * phase.acceleration.x;
        velocity.y += dt * phase.acceleration.y;
      }

      const double dx = position.x - brake_start.x;
      const double dy = position.y - brake_start.y;
      const double px = north - brake_start.x;
      const double py = east - brake_start.y;
      const double fraction = std::clamp((px * dx + py * dy) / (dx * dx + dy * dy), 0.0, 1.0);
      const double clearance = std::hypot(px - fraction * dx, py - fraction * dy);
      const double progress = 20 - std::hypot(20 - position.x, position.y);
      std::cout << "1," << progress << ',' << clearance << ',' << brake_start.x << ','
                << brake_start.y << ',' << position.x << ',' << position.y << '\n';
    }
  }
}
