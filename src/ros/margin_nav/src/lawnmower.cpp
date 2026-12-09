#include "margin_nav/lawnmower.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

struct Vec {
  double x;
  double y;
};

static double cross(Vec a, Vec b) {
  return a.x * b.y - a.y * b.x;
}
static Vec subtract(Point2D a, Point2D b) {
  return {a.x - b.x, a.y - b.y};
}
static bool on_segment(Point2D a, Point2D b, Point2D p, double eps) {
  return std::abs(cross(subtract(b, a), subtract(p, a))) <= eps &&
         p.x >= std::min(a.x, b.x) - eps && p.x <= std::max(a.x, b.x) + eps &&
         p.y >= std::min(a.y, b.y) - eps && p.y <= std::max(a.y, b.y) + eps;
}
static int orientation(Point2D a, Point2D b, Point2D c, double eps) {
  const double value = cross(subtract(b, a), subtract(c, a));
  return value > eps ? 1 : value < -eps ? -1 : 0;
}
static bool intersects(Point2D a, Point2D b, Point2D c, Point2D d, double eps) {
  const int o1 = orientation(a, b, c, eps), o2 = orientation(a, b, d, eps);
  const int o3 = orientation(c, d, a, eps), o4 = orientation(c, d, b, eps);
  return (o1 != o2 && o3 != o4) || (o1 == 0 && on_segment(a, b, c, eps)) ||
         (o2 == 0 && on_segment(a, b, d, eps)) || (o3 == 0 && on_segment(c, d, a, eps)) ||
         (o4 == 0 && on_segment(c, d, b, eps));
}
std::string validate_search_area(const Area& area, double swath_width, double altitude) {
  if (area.corners.size() < 3) return "search area must contain at least 3 vertices.";
  if (!std::isfinite(swath_width) || swath_width <= 0.0)
    return "swath_width must be finite and > 0.";
  if (!std::isfinite(altitude) || altitude <= 0.0) return "altitude must be finite and > 0.";
  for (const auto& p : area.corners) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y))
      return "search area coordinates must be finite.";
  }
  const size_t n = area.corners.size();
  double min_x = area.corners.front().x, max_x = min_x;
  double min_y = area.corners.front().y, max_y = min_y;
  for (const auto& p : area.corners) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  const double scale = std::max(max_x - min_x, max_y - min_y);
  const double eps = std::numeric_limits<double>::epsilon() * scale * scale * 64.0;
  double twice_area = 0.0;
  const Point2D origin = area.corners.front();
  for (size_t i = 0; i < n; ++i) {
    const auto& a = area.corners[i];
    const auto& b = area.corners[(i + 1) % n];
    if (std::hypot(a.x - b.x, a.y - b.y) <= std::numeric_limits<double>::epsilon() * scale * 64.0)
      return "search area contains duplicate adjacent vertices.";
    twice_area += cross(subtract(a, origin), subtract(b, origin));
  }
  if (std::abs(twice_area) <= eps) return "search area must have non-zero area.";
  for (size_t i = 0; i < n; ++i) {
    const size_t i_next = (i + 1) % n;
    for (size_t j = i + 1; j < n; ++j) {
      const size_t j_next = (j + 1) % n;
      if (i == j || i_next == j || j_next == i) continue;
      if (intersects(
              area.corners[i], area.corners[i_next], area.corners[j], area.corners[j_next], eps))
        return "search area must not self-intersect.";
    }
  }
  return {};
}

std::vector<Waypoint> generate_lawnmower(const Area& area, double swath_width, double altitude) {
  const std::string error = validate_search_area(area, swath_width, altitude);
  if (!error.empty()) throw std::invalid_argument(error);

  // Principal axis of the polygon's vertices gives a deterministic long-axis sweep.
  double mean_x = 0.0, mean_y = 0.0;
  for (const auto& p : area.corners) {
    mean_x += p.x;
    mean_y += p.y;
  }
  mean_x /= area.corners.size();
  mean_y /= area.corners.size();
  double xx = 0.0, xy = 0.0, yy = 0.0;
  for (const auto& p : area.corners) {
    const double x = p.x - mean_x, y = p.y - mean_y;
    xx += x * x;
    xy += x * y;
    yy += y * y;
  }
  const double theta = 0.5 * std::atan2(2.0 * xy, xx - yy);
  // Preserve exact cardinal axes: cos(pi/2) roundoff can move a polygon
  // boundary outside the half-open scan intersection and drop an entire leg.
  Vec u = xy == 0.0 ? (xx >= yy ? Vec{1.0, 0.0} : Vec{0.0, 1.0})
                    : Vec{std::cos(theta), std::sin(theta)};
  if (u.x < 0.0 || (u.x == 0.0 && u.y < 0.0)) {
    u.x = -u.x;
    u.y = -u.y;
  }
  const Vec v{-u.y, u.x};
  std::vector<Vec> projected;
  double min_u = std::numeric_limits<double>::infinity(), max_u = -min_u;
  double min_v = min_u, max_v = -min_u;
  for (const auto& p : area.corners) {
    Vec q{p.x * u.x + p.y * u.y, p.x * v.x + p.y * v.y};
    projected.push_back(q);
    min_u = std::min(min_u, q.x);
    max_u = std::max(max_u, q.x);
    min_v = std::min(min_v, q.y);
    max_v = std::max(max_v, q.y);
  }
  const double width = max_v - min_v;
  const size_t count = std::max<size_t>(2, static_cast<size_t>(std::ceil(width / swath_width)) + 1);
  std::vector<Waypoint> path;
  for (size_t line = 0; line < count; ++line) {
    const double scan = min_v + width * static_cast<double>(line) / (count - 1);
    // The half-open crossing rule intentionally excludes the upper boundary. Evaluate
    // that final sweep an ULP inward, then place its endpoints back on the boundary.
    const double scan_eval = line + 1 == count ? std::nextafter(scan, min_v) : scan;
    std::vector<double> hits;
    for (size_t i = 0; i < projected.size(); ++i) {
      const Vec a = projected[i], b = projected[(i + 1) % projected.size()];
      if ((a.y <= scan_eval && b.y > scan_eval) || (b.y <= scan_eval && a.y > scan_eval))
        hits.push_back(a.x + (scan_eval - a.y) * (b.x - a.x) / (b.y - a.y));
    }
    std::sort(hits.begin(), hits.end());
    for (size_t i = 0; i + 1 < hits.size(); i += 2) {
      double a = hits[i], b = hits[i + 1];
      if (b - a <= 1e-10) continue;
      if ((line + i / 2) % 2 != 0) std::swap(a, b);
      for (double along : {a, b}) {
        path.push_back({along * u.x + scan * v.x, along * u.y + scan * v.y, altitude});
      }
    }
  }
  return path;
}
