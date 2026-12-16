#include "path_smoother.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

namespace roboracer_sim
{

// Advance a rear-axle pose along a constant-curvature arc. Distance is in metres.
Pose2D advance_pose(const Pose2D & pose, double curvature, double distance)
{
  const double turn = distance * curvature;
  const double half_turn = turn / 2.0;
  const double chord = std::abs(half_turn) < 1e-8 ?
    distance : distance * std::sin(half_turn) / half_turn;

  return {
    pose.x + chord * std::cos(pose.yaw + half_turn),
    pose.y + chord * std::sin(pose.yaw + half_turn),
    std::remainder(pose.yaw + turn, kTwoPi)
  };
}

int arc_samples(const Arc & arc, double sample_spacing)
{
  return std::max(1, static_cast<int>(std::ceil(arc.length / sample_spacing)));
}

static std::optional<Arc> arc_to_point(const Pose2D & from, double x, double y)
{
  const double dx = x - from.x;
  const double dy = y - from.y;
  const double c = std::cos(from.yaw);
  const double s = std::sin(from.yaw);
  const double ahead = c * dx + s * dy;
  const double lateral = -s * dx + c * dy;
  if (ahead <= 0.0) {
    return std::nullopt;
  }
  if (std::abs(lateral) < 1e-10) {
    return Arc{0.0, ahead};
  }
  const double curvature = 2.0 * lateral / (dx * dx + dy * dy);
  return Arc{curvature, 2.0 * std::atan2(lateral, ahead) / curvature};
}

// Join two forward arcs at a common tangent.
std::optional<Biarc> fit_biarc(const Pose2D & from, const Pose2D & start)
{
  const double dx = start.x - from.x;
  const double dy = start.y - from.y;
  const double from_x = std::cos(from.yaw);
  const double from_y = std::sin(from.yaw);
  const double start_x = std::cos(start.yaw);
  const double start_y = std::sin(start.yaw);

  // Solve the equal-tangent-length biarc construction for the join point.
  const double b = dx * (from_x + start_x) + dy * (from_y + start_y);
  if (b <= 0.0) {
    return std::nullopt;
  }
  const double a = std::max(0.0, 2.0 * (1.0 - from_x * start_x - from_y * start_y));
  const double distance_squared = dx * dx + dy * dy;
  const double d = distance_squared / (b + std::sqrt(b * b + a * distance_squared));
  const double join_x = (from.x + start.x + d * (from_x - start_x)) / 2.0;
  const double join_y = (from.y + start.y + d * (from_y - start_y)) / 2.0;

  const auto first = arc_to_point(from, join_x, join_y);
  if (!first) {
    return std::nullopt;
  }
  const auto join = advance_pose(from, first->curvature, first->length);
  const auto second = arc_to_point(join, start.x, start.y);
  if (!second) {
    return std::nullopt;
  }

  const auto end = advance_pose(join, second->curvature, second->length);
  if (std::abs(std::remainder(end.yaw - start.yaw, kTwoPi)) > 1e-6 ||
    std::hypot(end.x - start.x, end.y - start.y) > 1e-6)
  {
    return std::nullopt;
  }

  return Biarc{*first, join, *second};
}

namespace
{

using Vector = Eigen::VectorXd;
using SparseMatrix = Eigen::SparseMatrix<double>;
using Triplet = Eigen::Triplet<double>;

constexpr double kOffsetStep = 0.025;
constexpr int kOffsetSteps = 6;
constexpr double kMaxYawAdjustment = 0.12;
constexpr double kCurvatureChangeWeight = 0.4;
constexpr double kPoseWeight = 0.8;
constexpr double kBoundScale = 10.0;
constexpr double kRaceSpeed = 1.45;
constexpr double kLateralAcceleration = 0.9;
constexpr double kLapTimeWeight = 8.0;
using WallClock = std::chrono::steady_clock;

double travel_time(const Arc & arc)
{
  const double inverse_speed = std::max(
    1.0 / kRaceSpeed, std::sqrt(std::abs(arc.curvature) / kLateralAcceleration));
  return arc.length * inverse_speed;
}

Pose2D adjust_pose(const Pose2D & pose, double lateral, double yaw)
{
  return {
    pose.x - lateral * std::sin(pose.yaw),
    pose.y + lateral * std::cos(pose.yaw),
    std::remainder(pose.yaw + yaw, kTwoPi)
  };
}

double clear_offset(
  const Pose2D & pose, double direction,
  const std::function<bool(const Pose2D &)> & pose_is_free)
{
  for (int step = 1; step <= kOffsetSteps; ++step) {
    if (!pose_is_free(adjust_pose(pose, direction * step * kOffsetStep, 0.0))) {
      return (step - 1) * kOffsetStep;
    }
  }
  return kOffsetSteps * kOffsetStep;
}

// ADMM for min 0.5 x'Hx + g'x subject to lower <= A*x <= upper.
// Factor once, then alternate the quadratic solve and projection onto the bounds.
std::optional<Vector> solve_qp(
  const SparseMatrix & hessian, const Vector & gradient, const SparseMatrix & constraints,
  const Vector & lower, const Vector & upper, WallClock::time_point deadline)
{
  constexpr double rho = 1.0;
  constexpr double tolerance = 1e-4;
  const SparseMatrix transpose = constraints.transpose();
  SparseMatrix system = hessian + rho * (transpose * constraints);
  Eigen::SimplicialLDLT<SparseMatrix> factor(system);
  if (factor.info() != Eigen::Success) {
    return std::nullopt;
  }

  Vector projected = Vector::Zero(lower.size()).cwiseMax(lower).cwiseMin(upper);
  Vector dual = Vector::Zero(lower.size());
  Vector solution = Vector::Zero(gradient.size());
  for (int iteration = 0; iteration < 80 && WallClock::now() < deadline; ++iteration) {
    solution = factor.solve(rho * (transpose * (projected - dual)) - gradient);
    const Vector value = constraints * solution;
    const Vector previous = projected;
    projected = (value + dual).cwiseMax(lower).cwiseMin(upper);
    dual += value - projected;
    if ((value - projected).lpNorm<Eigen::Infinity>() <= tolerance &&
      (rho * (transpose * (projected - previous))).lpNorm<Eigen::Infinity>() <= tolerance)
    {
      break;
    }
  }
  // An approximate iterate can still be useful. The caller verifies the exact
  // curve, including its length, curvature and swept footprint, before using it.
  if (!solution.allFinite()) {
    return std::nullopt;
  }
  return solution;
}

}  // namespace

std::optional<std::vector<Pose2D>> smooth_path_qp(
  const std::vector<Pose2D> & seed, double max_curvature, double max_length,
  const std::function<bool(const Pose2D &)> & pose_is_free,
  const std::function<bool(const Pose2D &, const Arc &)> & arc_is_free,
  WallClock::time_point deadline)
{
  if (seed.size() < 4) {
    return std::nullopt;
  }

  // Treat the duplicate endpoint of a lap as the same variable as its first knot.
  // An open path still has fixed start and end poses.
  const int knot_count = static_cast<int>(seed.size());
  const auto & start = seed.front();
  const auto & end = seed.back();
  const bool closed = std::hypot(end.x - start.x, end.y - start.y) < 1e-6 &&
    std::abs(std::remainder(end.yaw - start.yaw, kTwoPi)) < 1e-6;
  const int first_variable = closed ? 0 : 1;
  const int variable_count = 2 * (knot_count - 1 - first_variable);
  const int arc_count = 2 * (knot_count - 1);

  Vector seed_curvature(arc_count);
  std::vector<Triplet> curvature_entries;
  Vector time_gradient = Vector::Zero(variable_count);
  double seed_time = 0.0;
  constexpr double delta = 1e-5;
  for (int i = 0; i + 1 < knot_count; ++i) {
    if (WallClock::now() >= deadline) {
      return std::nullopt;
    }
    const auto & from = seed[i];
    const auto & to = seed[i + 1];
    const auto arc = fit_biarc(from, to);
    if (!arc) {
      return std::nullopt;
    }
    seed_curvature.segment<2>(2 * i) << arc->first.curvature, arc->second.curvature;
    const double time = travel_time(arc->first) + travel_time(arc->second);
    seed_time += time;

    // Each arc depends only on the two knots at its ends.
    for (int knot = i; knot <= i + 1; ++knot) {
      const int variable_knot = closed ? knot % (knot_count - 1) : knot;
      if (variable_knot < first_variable || variable_knot == knot_count - 1) {
        continue;
      }
      for (int component = 0; component < 2; ++component) {
        const double lateral = component == 0 ? delta : 0.0;
        const double yaw = component == 1 ? delta : 0.0;
        const auto offset = adjust_pose(seed[knot], lateral, yaw);
        const auto perturbed = knot == i ? fit_biarc(offset, to) : fit_biarc(from, offset);
        if (!perturbed) {
          return std::nullopt;
        }
        const int col = 2 * (variable_knot - first_variable) + component;
        curvature_entries.emplace_back(
          2 * i, col, (perturbed->first.curvature - arc->first.curvature) / delta);
        curvature_entries.emplace_back(
          2 * i + 1, col, (perturbed->second.curvature - arc->second.curvature) / delta);
        if (closed) {
          time_gradient[col] +=
            (travel_time(perturbed->first) + travel_time(perturbed->second) - time) / delta;
        }
      }
    }
  }

  SparseMatrix curvature_jacobian(arc_count, variable_count);
  curvature_jacobian.setFromTriplets(curvature_entries.begin(), curvature_entries.end());
  const int change_count = closed ? arc_count : arc_count - 1;
  std::vector<Triplet> change_entries;
  for (int i = 0; i < change_count; ++i) {
    change_entries.emplace_back(i, i, -1.0);
    change_entries.emplace_back(i, (i + 1) % arc_count, 1.0);
  }
  SparseMatrix changes(change_count, arc_count);
  changes.setFromTriplets(change_entries.begin(), change_entries.end());

  const SparseMatrix change_jacobian = changes * curvature_jacobian;
  SparseMatrix hessian = curvature_jacobian.transpose() * curvature_jacobian +
    kCurvatureChangeWeight * (change_jacobian.transpose() * change_jacobian);
  for (int i = 0; i < variable_count; ++i) {
    hessian.coeffRef(i, i) += kPoseWeight;
  }
  const Vector gradient = curvature_jacobian.transpose() * seed_curvature +
    kCurvatureChangeWeight * (change_jacobian.transpose() * (changes * seed_curvature)) +
    kLapTimeWeight * time_gradient;

  Vector lower(arc_count + variable_count);
  Vector upper(arc_count + variable_count);
  // Leave room for errors in the linearization at saturated steering.
  const double linearized_limit = 0.98 * max_curvature;
  lower.head(arc_count) = -linearized_limit - seed_curvature.array();
  upper.head(arc_count) = linearized_limit - seed_curvature.array();
  for (int i = first_variable; i + 1 < knot_count; ++i) {
    const int col = 2 * (i - first_variable);
    if (WallClock::now() >= deadline) {
      return std::nullopt;
    }
    // Scale the offset constraints to a comparable order to the curvature rows.
    lower.segment<2>(arc_count + col) <<
      -kBoundScale * clear_offset(seed[i], -1.0, pose_is_free), -kBoundScale * kMaxYawAdjustment;
    upper.segment<2>(arc_count + col) <<
      kBoundScale * clear_offset(seed[i], 1.0, pose_is_free), kBoundScale * kMaxYawAdjustment;
    curvature_entries.emplace_back(arc_count + col, col, kBoundScale);
    curvature_entries.emplace_back(arc_count + col + 1, col + 1, kBoundScale);
  }
  SparseMatrix constraints(arc_count + variable_count, variable_count);
  constraints.setFromTriplets(curvature_entries.begin(), curvature_entries.end());

  const auto solve_deadline = deadline - std::chrono::milliseconds(8);
  const auto correction = solve_qp(hessian, gradient, constraints, lower, upper, solve_deadline);
  if (!correction) {
    return std::nullopt;
  }

  // Clamp the trust region after the approximate solve. Back off the step
  // when the linearized curvature or clearance bounds were too optimistic.
  const Vector offset = correction->cwiseMax(lower.segment(arc_count, variable_count) / kBoundScale)
    .cwiseMin(upper.segment(arc_count, variable_count) / kBoundScale);
  const double seed_score = seed_curvature.squaredNorm() +
    kCurvatureChangeWeight * (changes * seed_curvature).squaredNorm();
  for (const double fraction : {1.0, 0.5, 0.25, 0.125, 0.0625}) {
    if (WallClock::now() >= deadline) {
      break;
    }
    auto candidate = seed;
    for (int i = first_variable; i + 1 < knot_count; ++i) {
      const int col = 2 * (i - first_variable);
      candidate[i] = adjust_pose(seed[i], fraction * offset[col], fraction * offset[col + 1]);
    }

    if (closed) {
      candidate.back() = candidate.front();
    }
    Vector curvature(arc_count);
    double length = 0.0;
    double time = 0.0;
    bool valid = pose_is_free(candidate.front());
    for (int i = 0; valid && i + 1 < knot_count; ++i) {
      if (WallClock::now() >= deadline) {
        return std::nullopt;
      }
      const auto arc = fit_biarc(candidate[i], candidate[i + 1]);
      if (!arc || std::abs(arc->first.curvature) > max_curvature + 1e-8 ||
        std::abs(arc->second.curvature) > max_curvature + 1e-8 ||
        !arc_is_free(candidate[i], arc->first) || !arc_is_free(arc->join, arc->second))
      {
        valid = false;
        break;
      }
      length += arc->first.length + arc->second.length;
      time += travel_time(arc->first) + travel_time(arc->second);
      curvature.segment<2>(2 * i) << arc->first.curvature, arc->second.curvature;
    }
    if (!valid || length > max_length + 1e-8 || (closed && time > seed_time + 1e-6)) {
      continue;
    }
    const double score = curvature.squaredNorm() +
      kCurvatureChangeWeight * (changes * curvature).squaredNorm();
    const double time_gain = closed ? kLapTimeWeight * (seed_time - time) : 0.0;
    if (score + kPoseWeight * (fraction * offset).squaredNorm() <
      seed_score + 2.0 * time_gain - 1e-5)
    {
      return candidate;
    }
  }

  return std::nullopt;
}

}  // namespace roboracer_sim
