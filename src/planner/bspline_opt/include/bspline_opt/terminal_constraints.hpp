#pragma once
#include "bspline_opt/uniform_bspline.h"
#include <cmath>
#include <stdexcept>

namespace ego_planner
{
inline const char* goalOccupancyReason(int raw, int inflated)
{
  if (raw < 0 || inflated < 0) return "outside_map";
  if (raw > 0) return "occupied";
  if (inflated > 0) return "inflation_only";
  return nullptr;
}

// For a uniform cubic spline at its right endpoint:
// p=(A+4B+C)/6, v=(C-A)/(2h), a=(A-2B+C)/h^2.
// Apply before optimization/collision checking, never patch a published curve.
inline void constrainCubicTerminal(Eigen::MatrixXd& points, double h,
                                   const Eigen::Vector3d& p, const Eigen::Vector3d& v,
                                   const Eigen::Vector3d& a)
{
  if (points.rows() != 3 || points.cols() < 7 || !points.allFinite() ||
      !p.allFinite() || !v.allFinite() || !a.allFinite() || !std::isfinite(h) || h <= 0.)
    throw std::invalid_argument("invalid fixed-terminal cubic spline");
  points.col(points.cols() - 3) = p - h * v + h * h / 3. * a;
  points.col(points.cols() - 2) = p - h * h / 6. * a;
  points.col(points.cols() - 1) = p + h * v + h * h / 3. * a;
}

// Complete fixed-goal segments need collision checks through their endpoint,
// including the last third omitted by the default receding-horizon optimizer.
template<class Occupied>
bool completeSplineClear(UniformBspline& spline, double resolution, Occupied occupied)
{
  const double duration = spline.getTimeSum();
  if (!std::isfinite(duration) || duration <= 0. || !std::isfinite(resolution) || resolution <= 0.)
    return false;
  const Eigen::MatrixXd velocity = spline.getDerivative().getControlPoint();
  if (!velocity.allFinite()) return false;
  double max_speed = 0.;
  for (int i = 0; i < velocity.cols(); ++i) max_speed = std::max(max_speed, velocity.col(i).norm());
  const double dt = std::min(.05, resolution / (2. * std::max(max_speed, .01)));
  const double count = std::ceil(duration / dt);
  if (!std::isfinite(count) || count > 100000.) return false;
  const int steps = std::max(1, static_cast<int>(count));
  for (int i = 0; i <= steps; ++i)
  {
    const Eigen::Vector3d p = spline.evaluateDeBoorT(duration * i / steps);
    if (!p.allFinite() || occupied(p)) return false;
  }
  return true;
}
}
