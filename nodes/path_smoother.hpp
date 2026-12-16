#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <vector>

namespace roboracer_sim
{

inline constexpr double kTwoPi = 6.283185307179586;

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

struct Arc
{
  double curvature;
  double length;
};

struct Biarc
{
  Arc first;
  Pose2D join;
  Arc second;
};

// Advance a rear-axle pose along a constant-curvature arc.
Pose2D advance_pose(const Pose2D & pose, double curvature, double distance);
int arc_samples(const Arc & arc, double sample_spacing);
std::optional<Biarc> fit_biarc(const Pose2D & from, const Pose2D & to);

std::optional<std::vector<Pose2D>> smooth_path_qp(
  const std::vector<Pose2D> & seed, double max_curvature, double max_length,
  const std::function<bool(const Pose2D &)> & pose_is_free,
  const std::function<bool(const Pose2D &, const Arc &)> & arc_is_free,
  std::chrono::steady_clock::time_point deadline);

}  // namespace roboracer_sim
