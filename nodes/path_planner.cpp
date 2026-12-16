#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "path_smoother.hpp"

namespace roboracer_sim
{

constexpr double kWheelbase = 0.325;  // metres, from roboracer.urdf.xacro

double steering_to_curvature(double steering_angle_rad, double wheelbase = kWheelbase)
{
  return std::tan(steering_angle_rad) / wheelbase;
}

struct PoseBin
{
  int x;
  int y;
  int heading;

  bool operator==(const PoseBin & other) const
  {
    return x == other.x && y == other.y && heading == other.heading;
  }
};

struct PoseBinHash
{
  std::size_t operator()(const PoseBin & bin) const
  {
    std::size_t hash = 0;
    for (const int component : {bin.x, bin.y, bin.heading}) {
      hash ^= std::hash<int>{}(component) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
    }
    return hash;
  }
};

// Use positive xy_resolution and heading_bins. Equal keys identify poses to merge.
PoseBin quantize_pose(const Pose2D & pose, double xy_resolution, int heading_bins)
{
  const double turns = std::remainder(pose.yaw, kTwoPi) / kTwoPi;
  const auto heading = std::lround(turns * heading_bins);
  return {
    static_cast<int>(std::floor(pose.x / xy_resolution)),
    static_cast<int>(std::floor(pose.y / xy_resolution)),
    static_cast<int>((heading + heading_bins) % heading_bins)
  };
}

using NodeIndex = std::size_t;

struct SearchNode
{
  Pose2D pose;
  double cost_from_start;
  std::optional<NodeIndex> parent_index;
};

struct QueueEntry
{
  double cost_from_start;
  NodeIndex node_index;

  bool operator>(const QueueEntry & other) const
  {
    return cost_from_start > other.cost_from_start;
  }
};

// Append nodes so parent indices stay valid. On pop, skip entries whose index
// is no longer the best one for their pose bin.
using SearchNodes = std::vector<SearchNode>;
using OpenSet = std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>>;
using BestNodeByBin = std::unordered_map<PoseBin, NodeIndex, PoseBinHash>;

using WallClock = std::chrono::steady_clock;

enum class Space {free, unknown, occupied};

constexpr double kPrimitiveLength = 0.25;
constexpr double kMaxCurvature = 1.0;  // 1 m minimum turning radius
// The lap seam can be wider than a search bin. The connector still has to
// reach the exact start pose while satisfying the curvature and footprint checks.
constexpr double kLapConnectionLength = 1.5;
constexpr double kRaceWallBuffer = 0.075;
constexpr double kRaceCaptureDistance = 0.09;
constexpr double kRaceCaptureHeading = 0.20;
constexpr double kLapHeadingTolerance = kTwoPi / 8.0;  // 45 degrees
constexpr int kHeadingBins = 72;
constexpr auto kSearchBudget = std::chrono::milliseconds(30);
constexpr auto kSmoothingBudget = std::chrono::milliseconds(25);
constexpr double kOpenHorizon = 2.5;
constexpr double kMinimumOpenPath = 0.4;

bool is_closed(const std::vector<Pose2D> & path)
{
  return path.size() >= 4 &&
         std::hypot(path.front().x - path.back().x, path.front().y - path.back().y) < 1e-6 &&
         std::abs(std::remainder(path.front().yaw - path.back().yaw, kTwoPi)) < 1e-6;
}

std::vector<Pose2D> reconstruct_path(const SearchNodes & nodes, NodeIndex goal_index)
{
  std::vector<Pose2D> path;
  for (std::optional<NodeIndex> index = goal_index; index; ) {
    const auto & node = nodes.at(*index);
    path.push_back(node.pose);
    index = node.parent_index;
  }
  std::reverse(path.begin(), path.end());
  return path;
}

struct ArcCheck
{
  Space space;
  double free_length;
};

class FootprintChecker
{
public:
  FootprintChecker(const nav_msgs::msg::OccupancyGrid & map, int occupied_threshold)
  : map_(map),
    occupied_threshold_(occupied_threshold),
    origin_yaw_(tf2::getYaw(map.info.origin.orientation)),
    origin_cos_(std::cos(origin_yaw_)),
    origin_sin_(std::sin(origin_yaw_)),
    resolution_(map.info.resolution),
    sample_spacing_(std::min(0.025, resolution_ / 2.0)),
    stride_(static_cast<std::size_t>(map.info.width) + 1)
  {
    auto counts = std::make_shared<std::vector<std::uint32_t>>(
      stride_ * (static_cast<std::size_t>(map.info.height) + 1), 0);
    for (std::size_t y = 0; y < map.info.height; ++y) {
      std::uint32_t row_count = 0;
      for (std::size_t x = 0; x < map.info.width; ++x) {
        const auto value = map.data[y * map.info.width + x];
        row_count += static_cast<std::uint32_t>(value < 0 || value >= occupied_threshold_);
        (*counts)[(y + 1) * stride_ + x + 1] = (*counts)[y * stride_ + x + 1] + row_count;
      }
    }
    nonfree_ = std::move(counts);
  }

  FootprintChecker with_wall_buffer(double margin) const
  {
    auto checker = *this;
    checker.clearance_ += margin;
    return checker;
  }

  Space check_pose(const Pose2D & pose) const
  {
    // Rear axle to the centre of the car's rectangle. The half-width covers
    // the steered wheels. Add 2 cm clearance and padding between sweep samples.
    const double sweep_padding = (1.0 + kMaxCurvature * 0.45) * sample_spacing_ / 2.0;
    const double half_length = 0.2225 + clearance_ + sweep_padding;
    const double half_width = 0.178 + clearance_ + sweep_padding;

    const double dx = pose.x - map_.info.origin.position.x;
    const double dy = pose.y - map_.info.origin.position.y;
    const double c = std::cos(pose.yaw - origin_yaw_);
    const double s = std::sin(pose.yaw - origin_yaw_);
    const double center_x = origin_cos_ * dx + origin_sin_ * dy + c * kWheelbase / 2.0;
    const double center_y = -origin_sin_ * dx + origin_cos_ * dy + s * kWheelbase / 2.0;

    const double extent_x = std::abs(c) * half_length + std::abs(s) * half_width;
    const double extent_y = std::abs(s) * half_length + std::abs(c) * half_width;
    const int min_x = static_cast<int>(std::floor((center_x - extent_x) / resolution_));
    const int max_x = static_cast<int>(std::floor((center_x + extent_x) / resolution_));
    const int min_y = static_cast<int>(std::floor((center_y - extent_y) / resolution_));
    const int max_y = static_cast<int>(std::floor((center_y + extent_y) / resolution_));
    if (rectangle_is_free(min_x, min_y, max_x, max_y)) {
      return Space::free;
    }
    const double cell_projection = (std::abs(c) + std::abs(s)) * resolution_ / 2.0;

    Space result = Space::free;
    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        const int value = cell_value(x, y);
        if (value >= 0 && value < occupied_threshold_) {
          continue;
        }

        // The cell and rectangle already overlap on the grid axes. Check the
        // other two separating axes, in the car's frame.
        const double cell_x = (x + 0.5) * resolution_ - center_x;
        const double cell_y = (y + 0.5) * resolution_ - center_y;
        if (std::abs(c * cell_x + s * cell_y) > half_length + cell_projection ||
          std::abs(-s * cell_x + c * cell_y) > half_width + cell_projection)
        {
          continue;
        }

        if (value >= occupied_threshold_) {
          return Space::occupied;
        }
        result = Space::unknown;
      }
    }
    return result;
  }

  ArcCheck check_arc(const Pose2D & start, const Arc & arc) const
  {
    const int count = arc_samples(arc, sample_spacing_);
    double free_length = 0.0;
    for (int i = 1; i <= count; ++i) {
      const double length = arc.length * i / count;
      const auto result = check_pose(advance_pose(start, arc.curvature, length));
      if (result != Space::free) {
        return {result, free_length};
      }
      free_length = length;
    }
    return {Space::free, arc.length};
  }

private:
  bool rectangle_is_free(int left, int bottom, int right, int top) const
  {
    if (left < 0 || bottom < 0 ||
      static_cast<unsigned>(right) >= map_.info.width ||
      static_cast<unsigned>(top) >= map_.info.height)
    {
      return false;
    }
    const auto lower = static_cast<std::size_t>(bottom) * stride_;
    const auto upper = (static_cast<std::size_t>(top) + 1) * stride_;
    const auto & counts = *nonfree_;
    return counts[upper + right + 1] - counts[lower + right + 1] ==
           counts[upper + left] - counts[lower + left];
  }

  int cell_value(int x, int y) const
  {
    if (x < 0 || y < 0 ||
      static_cast<unsigned>(x) >= map_.info.width || static_cast<unsigned>(y) >= map_.info.height)
    {
      return -1;
    }
    return map_.data[static_cast<std::size_t>(y) * map_.info.width + x];
  }

  const nav_msgs::msg::OccupancyGrid & map_;
  const int occupied_threshold_;
  double clearance_ = 0.02;
  const double origin_yaw_;
  const double origin_cos_;
  const double origin_sin_;
  const double resolution_;
  const double sample_spacing_;
  const std::size_t stride_;
  std::shared_ptr<const std::vector<std::uint32_t>> nonfree_;
};

std::optional<std::vector<Pose2D>> connect_poses(
  const Pose2D & from, const Pose2D & start, const FootprintChecker & footprint,
  double remaining_length)
{
  const auto arc = fit_biarc(from, start);
  if (!arc || std::abs(arc->first.curvature) > kMaxCurvature + 1e-9 ||
    std::abs(arc->second.curvature) > kMaxCurvature + 1e-9 ||
    arc->first.length + arc->second.length > std::min(kLapConnectionLength, remaining_length) ||
    footprint.check_arc(from, arc->first).space != Space::free ||
    footprint.check_arc(arc->join, arc->second).space != Space::free)
  {
    return std::nullopt;
  }

  std::vector<Pose2D> connection;
  for (const auto & arc_start : {std::make_pair(arc->first, from), std::make_pair(arc->second, arc->join)}) {
    const auto & arc = arc_start.first;
    const int count = arc_samples(arc, kPrimitiveLength);
    for (int i = 1; i <= count; ++i) {
      connection.push_back(advance_pose(arc_start.second, arc.curvature, arc.length * i / count));
    }
  }
  connection.back() = start;
  return connection;
}

bool path_is_free(const std::vector<Pose2D> & path, const FootprintChecker & footprint)
{
  if (footprint.check_pose(path.front()) != Space::free) {
    return false;
  }
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const auto arc = fit_biarc(path[i], path[i + 1]);
    if (!arc || footprint.check_arc(path[i], arc->first).space != Space::free ||
      footprint.check_arc(arc->join, arc->second).space != Space::free)
    {
      return false;
    }
  }
  return true;
}

constexpr double kCurvatures[] = {
  0.0, -kMaxCurvature / 2.0, kMaxCurvature / 2.0, -kMaxCurvature, kMaxCurvature
};

class LapSearch
{
public:
  LapSearch(const Pose2D & start, double xy_resolution, double max_length)
  : start_(start), xy_resolution_(xy_resolution), max_length_(max_length),
    nodes_{{start, 0.0, std::nullopt}},
    best_{{quantize_pose(start, xy_resolution, kHeadingBins), 0}}
  {
    queue_.push({0.0, 0});
  }

  bool finished() const {return queue_.empty() || nodes_.size() >= 200000;}

  std::optional<std::vector<Pose2D>> advance(const FootprintChecker & footprint)
  {
    const auto deadline = WallClock::now() + kSearchBudget;
    while (!finished() && WallClock::now() < deadline) {
      const auto entry = queue_.top();
      queue_.pop();
      const auto current = nodes_[entry.node_index];
      if (best_.at(quantize_pose(current.pose, xy_resolution_, kHeadingBins)) != entry.node_index) {
        continue;
      }

      const double remaining = max_length_ - current.cost_from_start;
      if (current.cost_from_start + kLapConnectionLength >= kTwoPi / kMaxCurvature &&
        std::hypot(current.pose.x - start_.x, current.pose.y - start_.y) <= kLapConnectionLength &&
        std::abs(std::remainder(current.pose.yaw - start_.yaw, kTwoPi)) <= kLapHeadingTolerance)
      {
        if (const auto seam = connect_poses(current.pose, start_, footprint, remaining)) {
          auto path = reconstruct_path(nodes_, entry.node_index);
          path.insert(path.end(), seam->begin(), seam->end());
          return path;
        }
      }

      if (remaining <= kPrimitiveLength) {
        continue;
      }
      for (const double curvature : kCurvatures) {
        const Arc arc{curvature, kPrimitiveLength};
        if (footprint.check_arc(current.pose, arc).space != Space::free) {
          continue;
        }
        const auto next = advance_pose(current.pose, curvature, arc.length);
        const auto bin = quantize_pose(next, xy_resolution_, kHeadingBins);
        const double cost = current.cost_from_start + arc.length;
        const auto existing = best_.find(bin);
        if (existing != best_.end() && nodes_[existing->second].cost_from_start <= cost) {
          continue;
        }
        const auto index = nodes_.size();
        nodes_.push_back({next, cost, entry.node_index});
        best_.insert_or_assign(bin, index);
        queue_.push({cost, index});
      }
    }
    return std::nullopt;
  }

private:
  Pose2D start_;
  double xy_resolution_;
  double max_length_;
  SearchNodes nodes_;
  BestNodeByBin best_;
  OpenSet queue_;
};

class WallDistances
{
public:
  WallDistances(const nav_msgs::msg::OccupancyGrid & map, int occupied_threshold)
  : width_(static_cast<int>(map.info.width)), height_(static_cast<int>(map.info.height)),
    resolution_(map.info.resolution), origin_x_(map.info.origin.position.x),
    origin_y_(map.info.origin.position.y),
    origin_cos_(std::cos(tf2::getYaw(map.info.origin.orientation))),
    origin_sin_(std::sin(tf2::getYaw(map.info.origin.orientation))),
    distances_(map.data.size(), std::numeric_limits<float>::infinity())
  {
    bool found_wall = false;
    for (std::size_t i = 0; i < map.data.size(); ++i) {
      if (map.data[i] >= occupied_threshold) {
        distances_[i] = 0.0f;
        found_wall = true;
      }
    }
    if (!found_wall) {
      distances_.clear();
      return;
    }

    // Propagate distance from occupied cells with axial and diagonal step costs.
    // Unknown cells still fail the footprint check, but do not pull the line
    // away from an unmapped frontier as if it were a wall.
    const float axial = static_cast<float>(resolution_);
    const float diagonal = axial * std::sqrt(2.0f);
    for (const int direction : {1, -1}) {
      for (int row = 0; row < height_; ++row) {
        const int y = direction == 1 ? row : height_ - 1 - row;
        for (int column = 0; column < width_; ++column) {
          const int x = direction == 1 ? column : width_ - 1 - column;
          auto & value = distances_[index(x, y)];
          value = std::min(value, cell(x - direction, y) + axial);
          value = std::min(value, cell(x, y - direction) + axial);
          value = std::min(value, cell(x - 1, y - direction) + diagonal);
          value = std::min(value, cell(x + 1, y - direction) + diagonal);
        }
      }
    }
  }

  double at(const Pose2D & pose) const
  {
    if (distances_.empty()) {
      return 0.0;
    }
    const double center_x = pose.x + std::cos(pose.yaw) * kWheelbase / 2.0 - origin_x_;
    const double center_y = pose.y + std::sin(pose.yaw) * kWheelbase / 2.0 - origin_y_;
    const double gx = std::clamp(
      (origin_cos_ * center_x + origin_sin_ * center_y) / resolution_ - 0.5,
      0.0, static_cast<double>(width_ - 1));
    const double gy = std::clamp(
      (-origin_sin_ * center_x + origin_cos_ * center_y) / resolution_ - 0.5,
      0.0, static_cast<double>(height_ - 1));
    const int left = static_cast<int>(gx);
    const int bottom = static_cast<int>(gy);
    const int right = std::min(left + 1, width_ - 1);
    const int top = std::min(bottom + 1, height_ - 1);
    const double fx = gx - left;
    const double fy = gy - bottom;
    return (1.0 - fy) * ((1.0 - fx) * cell(left, bottom) + fx * cell(right, bottom)) +
           fy * ((1.0 - fx) * cell(left, top) + fx * cell(right, top));
  }

  double mean_along(const std::vector<Pose2D> & path) const
  {
    double distance = at(path.front());
    double total = 0.0;
    double length = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
      const auto & from = path[i - 1];
      const auto & to = path[i];
      const double step = std::hypot(to.x - from.x, to.y - from.y);
      const double next = at(to);
      total += step * (distance + next) / 2.0;
      length += step;
      distance = next;
    }
    return length > 0.0 ? total / length : 0.0;
  }

private:
  std::size_t index(int x, int y) const
  {
    return static_cast<std::size_t>(y) * width_ + x;
  }

  float cell(int x, int y) const
  {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) {
      return std::numeric_limits<float>::infinity();
    }
    return distances_[index(x, y)];
  }

  int width_;
  int height_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  double origin_cos_;
  double origin_sin_;
  std::vector<float> distances_;
};

struct OpenCandidate
{
  std::vector<Pose2D> path;
  double cost;
  double curvature;
  double wall_distance;
};

std::vector<Pose2D> plan_open_path(
  const Pose2D & start, const FootprintChecker & footprint, const WallDistances & walls,
  double max_length, WallClock::time_point deadline)
{
  constexpr std::size_t beam_width = 12;
  constexpr double clearance_weight = 2.0;
  constexpr double end_clearance_weight = 1.0;
  std::vector<OpenCandidate> beam{{{start}, 0.0, 0.0, walls.at(start)}};
  auto best_path = beam.front().path;
  double best_length = 0.0;
  double best_cost = 0.0;
  for (double length = 0.0; length < max_length && WallClock::now() < deadline; ) {
    const double step = std::min(kPrimitiveLength, max_length - length);
    std::vector<OpenCandidate> next_beam;
    for (const auto & candidate : beam) {
      if (WallClock::now() >= deadline) {
        break;
      }
      const auto & from = candidate.path.back();
      for (const double curvature : kCurvatures) {
        const auto check = footprint.check_arc(from, {curvature, step});
        if (check.free_length <= 0.0) {
          continue;
        }
        const double distance = length + check.free_length;
        const auto next = advance_pose(from, curvature, check.free_length);
        const double wall_distance = walls.at(next);
        const double clearance = (candidate.wall_distance + wall_distance) / 2.0;
        const double cost = candidate.cost + check.free_length *
          (0.25 * curvature * curvature - clearance_weight * clearance) +
          0.15 * std::abs(curvature - candidate.curvature) -
          end_clearance_weight * (wall_distance - candidate.wall_distance);
        if (distance > best_length + 1e-8 ||
          (distance >= best_length - 1e-8 && cost < best_cost))
        {
          best_path = candidate.path;
          best_path.push_back(next);
          best_length = distance;
          best_cost = cost;
        }
        if (check.space == Space::free) {
          next_beam.push_back({candidate.path, cost, curvature, wall_distance});
          next_beam.back().path.push_back(next);
        }
      }
    }
    std::sort(next_beam.begin(), next_beam.end(), [](const auto & a, const auto & b) {
      return a.cost < b.cost;
    });
    beam.clear();
    std::unordered_set<PoseBin, PoseBinHash> bins;
    for (auto & candidate : next_beam) {
      if (bins.insert(quantize_pose(candidate.path.back(), 0.1, kHeadingBins)).second) {
        beam.push_back(std::move(candidate));
        if (beam.size() == beam_width) {
          break;
        }
      }
    }
    if (beam.empty()) {
      break;
    }
    length += step;
  }
  return best_path;
}

struct LoopProgress
{
  std::size_t segment;
  Pose2D pose;
};

std::optional<LoopProgress> locate_on_loop(
  const std::vector<Pose2D> & path, const Pose2D & car, double tolerance)
{
  double best_distance = tolerance * tolerance;
  std::optional<LoopProgress> progress;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const auto & from = path[i];
    const auto & to = path[i + 1];
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length_squared = dx * dx + dy * dy;
    if (length_squared < 1e-12) {
      continue;
    }
    const double fraction = std::clamp(
      ((car.x - from.x) * dx + (car.y - from.y) * dy) / length_squared, 0.0, 1.0);
    const Pose2D point{
      from.x + fraction * dx, from.y + fraction * dy,
      from.yaw + fraction * std::remainder(to.yaw - from.yaw, kTwoPi)
    };
    const double ex = point.x - car.x;
    const double ey = point.y - car.y;
    const double distance = ex * ex + ey * ey;
    if (distance <= best_distance &&
      std::abs(std::remainder(point.yaw - car.yaw, kTwoPi)) < kTwoPi / 6.0)
    {
      best_distance = distance;
      progress = LoopProgress{i, point};
    }
  }
  return progress;
}

std::vector<Pose2D> rotate_loop(const std::vector<Pose2D> & path, const LoopProgress & progress)
{
  const auto size = path.size() - 1;
  std::vector<Pose2D> result{progress.pose};
  result.reserve(size + 2);
  for (std::size_t offset = 1; offset <= size; ++offset) {
    const auto & point = path[(progress.segment + offset) % size];
    const auto & previous = result.back();
    if (std::hypot(point.x - previous.x, point.y - previous.y) > 1e-6) {
      result.push_back(point);
    }
  }
  if (std::hypot(result.back().x - progress.pose.x, result.back().y - progress.pose.y) > 1e-6) {
    result.push_back(progress.pose);
  } else {
    result.back() = progress.pose;
  }
  return result;
}

std::optional<std::vector<Pose2D>> join_loop(
  const Pose2D & start, const std::vector<Pose2D> & loop, const LoopProgress & progress,
  const FootprintChecker & footprint)
{
  const auto size = loop.size() - 1;
  double advance = 0.0;
  Pose2D previous = progress.pose;
  for (std::size_t offset = 1; offset <= size; ++offset) {
    const auto index = (progress.segment + offset) % size;
    const auto & target = loop[index];
    advance += std::hypot(target.x - previous.x, target.y - previous.y);
    previous = target;
    if (advance < 0.45) {
      continue;
    }
    if (advance > kLapConnectionLength) {
      break;
    }
    auto connection = connect_poses(start, target, footprint, kLapConnectionLength);
    if (!connection) {
      continue;
    }

    // Publish a finite path through the merge. The controller drives it at
    // open-path speed until the car is close and aligned with the actual lap.
    connection->insert(connection->begin(), start);
    double preview = 0.0;
    for (std::size_t step = 1; step < size && preview < 1.2; ++step) {
      const auto & point = loop[(index + step) % size];
      preview += std::hypot(point.x - connection->back().x, point.y - connection->back().y);
      connection->push_back(point);
    }
    return connection;
  }
  return std::nullopt;
}

class PathPlanner : public rclcpp::Node
{
public:
  PathPlanner()
  : Node("path_planner"),
    base_frame_(declare_parameter<std::string>("base_frame", "base_footprint")),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameter<double>("max_path_length", 30.0);  // metres
    declare_parameter<int>("occupied_threshold", 65);
    declare_parameter<bool>("smooth_path", true);
    declare_parameter<double>("open_wall_buffer", 0.15);  // additional metres around the footprint
    declare_parameter<double>("loop_reuse_distance", 0.55);  // lateral distance in metres
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {map_ = map;});
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planner_path", 1);
    follow_pub_ = create_publisher<nav_msgs::msg::Path>("/planner_follow_path", 1);
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(200), [this]() {publish_path();});
  }

private:
  std::vector<Pose2D> compute_open_path(
    const Pose2D & start, const FootprintChecker & safety, double max_length)
  {
    if (!wall_distances_) {
      wall_distances_.emplace(*map_, cutoff_);
    }
    const auto & walls = *wall_distances_;
    const double buffer = get_parameter("open_wall_buffer").as_double();
    const double clearance = std::isfinite(buffer) ? std::clamp(buffer, 0.0, 0.5) : 0.15;
    const auto deadline = WallClock::now() + kSearchBudget;
    for (const double margin : {clearance, clearance / 2.0, 0.0}) {
      const auto footprint = safety.with_wall_buffer(margin);
      if (footprint.check_pose(start) != Space::free) {
        continue;
      }
      const auto search_deadline = margin > 0.0 ?
        std::min(deadline, WallClock::now() + kSearchBudget / 2) : deadline;
      auto path = plan_open_path(
        start, footprint, walls, std::min(max_length, kOpenHorizon), search_deadline);
      if (margin == 0.0 ||
        std::hypot(path.back().x - start.x, path.back().y - start.y) >= kMinimumOpenPath)
      {
        if (get_parameter("smooth_path").as_bool()) {
          if (auto refined = refine(path, footprint, max_length);
            refined && walls.mean_along(*refined) + 1e-4 >= walls.mean_along(path))
          {
            return std::move(*refined);
          }
        }
        return path;
      }
    }
    return {start};
  }

  std::optional<std::vector<Pose2D>> refine(
    const std::vector<Pose2D> & path, const FootprintChecker & footprint, double max_length) const
  {
    return smooth_path_qp(
      path, kMaxCurvature, max_length,
      [&footprint](const Pose2D & pose) {return footprint.check_pose(pose) == Space::free;},
      [&footprint](const Pose2D & pose, const Arc & arc) {
        return footprint.check_arc(pose, arc).space == Space::free;
      },
      WallClock::now() + kSmoothingBudget);
  }

  std::pair<std::vector<Pose2D>, std::vector<Pose2D>> update_path(const Pose2D & start)
  {
    const double max_length = get_parameter("max_path_length").as_double();
    const auto cutoff = get_parameter("occupied_threshold").as_int();
    const double xy_resolution = map_->info.resolution * 4.0;
    if (!std::isfinite(max_length) || max_length <= 0.0 || cutoff < 1 || cutoff > 100 ||
      !std::isfinite(xy_resolution) || xy_resolution <= 0.0 ||
      map_->info.width == 0 || map_->info.height == 0 ||
      map_->data.size() != static_cast<std::size_t>(map_->info.width) * map_->info.height)
    {
      loop_.clear();
      search_.reset();
      return {{start}, {start}};
    }

    if (frame_ != map_->header.frame_id || resolution_ != xy_resolution ||
      max_length_ != max_length || cutoff_ != cutoff)
    {
      frame_ = map_->header.frame_id;
      resolution_ = xy_resolution;
      max_length_ = max_length;
      cutoff_ = cutoff;
      loop_.clear();
      search_.reset();
    }
    const bool map_changed = checked_map_ != map_;
    if (map_changed || !footprint_ || footprint_cutoff_ != cutoff) {
      footprint_.emplace(*map_, static_cast<int>(cutoff));
      wall_distances_.reset();
      footprint_cutoff_ = static_cast<int>(cutoff);
      checked_map_ = map_;
    }
    const auto & safety = *footprint_;
    const auto race_footprint = safety.with_wall_buffer(kRaceWallBuffer);
    if (!loop_.empty() && map_changed && !path_is_free(loop_, race_footprint)) {
      loop_.clear();
      search_.reset();
    }
    if (safety.check_pose(start) != Space::free) {
      return {{start}, {start}};
    }

    const double distance = get_parameter("loop_reuse_distance").as_double();
    const double tolerance = std::isfinite(distance) ? std::clamp(distance, 0.1, 1.0) : 0.55;
    auto progress = locate_on_loop(loop_, start, tolerance);
    if (!loop_.empty() && !progress) {
      loop_.clear();
      search_.reset();
    }

    if (!progress) {
      const bool restart = search_ && search_->finished() &&
        (searched_map_ != map_ ||
        std::hypot(start.x - search_start_.x, start.y - search_start_.y) > tolerance ||
        std::abs(std::remainder(start.yaw - search_start_.yaw, kTwoPi)) > kTwoPi / 12.0);
      if ((!search_ || restart) && race_footprint.check_pose(start) == Space::free) {
        search_.emplace(start, xy_resolution, max_length);
        search_start_ = start;
        searched_map_ = map_;
      }
      if (auto candidate = search_ ? search_->advance(race_footprint) : std::nullopt) {
        progress = locate_on_loop(*candidate, start, tolerance);
        search_.reset();
        if (progress && is_closed(*candidate) && path_is_free(*candidate, race_footprint)) {
          loop_ = std::move(*candidate);
          refinement_settled_ = false;
        } else {
          progress.reset();
        }
      }
    }

    const bool smooth = get_parameter("smooth_path").as_bool();
    if (progress) {
      if (smooth && (!refinement_settled_ || map_changed || !smoothing_enabled_)) {
        auto candidate = refine(loop_, race_footprint, max_length);
        refinement_settled_ = !candidate;
        if (candidate) {
          if (auto updated = locate_on_loop(*candidate, start, tolerance)) {
            loop_ = std::move(*candidate);
            progress = updated;
          }
        }
      }
      smoothing_enabled_ = smooth;
      if (std::hypot(start.x - progress->pose.x, start.y - progress->pose.y) <=
        kRaceCaptureDistance &&
        std::abs(std::remainder(start.yaw - progress->pose.yaw, kTwoPi)) <= kRaceCaptureHeading)
      {
        return {loop_, rotate_loop(loop_, *progress)};
      }

      const auto merge_footprint = safety.with_wall_buffer(kRaceWallBuffer / 2.0);
      if (merge_footprint.check_pose(start) == Space::free) {
        if (auto merge = join_loop(start, loop_, *progress, merge_footprint)) {
          return {loop_, std::move(*merge)};
        }
      }
      return {loop_, compute_open_path(start, safety, max_length)};
    }

    refinement_settled_ = false;
    auto path = compute_open_path(start, safety, max_length);
    return {path, path};
  }

  void publish_path()
  {
    if (!map_ || map_->header.frame_id.empty()) {
      return;
    }

    const auto & map_frame = map_->header.frame_id;
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(map_frame, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "Waiting for the robot pose in the map: %s", error.what());
      return;
    }

    const Pose2D start{
      transform.transform.translation.x,
      transform.transform.translation.y,
      tf2::getYaw(transform.transform.rotation)
    };
    if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.yaw)) {
      return;
    }
    const auto [path, follow] = update_path(start);
    publish(path, map_frame, transform.header.stamp, path_pub_);
    publish(follow, map_frame, transform.header.stamp, follow_pub_);
  }

  static void publish(
    const std::vector<Pose2D> & path, const std::string & frame,
    const builtin_interfaces::msg::Time & stamp,
    const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & publisher)
  {
    nav_msgs::msg::Path message;
    message.header.frame_id = frame;
    message.header.stamp = stamp;
    message.poses.reserve(path.size());
    for (const auto & point : path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = message.header;
      pose.pose.position.x = point.x;
      pose.pose.position.y = point.y;
      tf2::Quaternion orientation;
      orientation.setRPY(0.0, 0.0, point.yaw);
      pose.pose.orientation = tf2::toMsg(orientation);
      message.poses.push_back(pose);
    }
    publisher->publish(message);
  }

  const std::string base_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr checked_map_;
  std::optional<FootprintChecker> footprint_;
  std::optional<WallDistances> wall_distances_;
  int footprint_cutoff_ = 0;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr searched_map_;
  std::string frame_;
  double resolution_ = 0.0;
  double max_length_ = 0.0;
  int cutoff_ = 0;
  std::optional<LapSearch> search_;
  Pose2D search_start_{};
  std::vector<Pose2D> loop_;
  bool refinement_settled_ = false;
  bool smoothing_enabled_ = true;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr follow_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roboracer_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roboracer_sim::PathPlanner>());
  rclcpp::shutdown();
  return 0;
}
