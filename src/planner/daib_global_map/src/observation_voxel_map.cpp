#include "daib_global_map/observation_voxel_map.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace daib_global_map
{
namespace
{

bool finite(const Point3 &point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

double distance(const Point3 &left, const Point3 &right)
{
  const double dx = left.x - right.x;
  const double dy = left.y - right.y;
  const double dz = left.z - right.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

ObservationVoxelMap::ObservationVoxelMap(const MapConfig &config)
    : config_(config)
{
  if (!std::isfinite(config_.resolution) || config_.resolution <= 0.0 ||
      !finite(config_.origin) || !finite(config_.size) ||
      config_.size.x <= 0.0 || config_.size.y <= 0.0 ||
      config_.size.z <= 0.0)
    throw std::invalid_argument("invalid voxel-map geometry");
  if (config_.hit_delta <= 0 || config_.miss_delta >= 0 ||
      config_.min_log_odds >= config_.free_threshold ||
      config_.free_threshold >= config_.occupied_threshold ||
      config_.occupied_threshold >= config_.max_log_odds)
    throw std::invalid_argument("invalid voxel-map occupancy thresholds");

  nx_ = static_cast<int>(std::ceil(config_.size.x / config_.resolution));
  ny_ = static_cast<int>(std::ceil(config_.size.y / config_.resolution));
  nz_ = static_cast<int>(std::ceil(config_.size.z / config_.resolution));
  const std::size_t count = static_cast<std::size_t>(nx_) * ny_ * nz_;
  if (count == 0 || count > config_.max_voxels)
    throw std::invalid_argument("voxel map exceeds configured memory bound");
  cells_.resize(count);
  stats_.voxel_count = count;
}

bool ObservationVoxelMap::worldToIndex(const Point3 &point,
                                       Index *index) const
{
  if (!index || !finite(point)) return false;
  index->x = static_cast<int>(std::floor(
      (point.x - config_.origin.x) / config_.resolution));
  index->y = static_cast<int>(std::floor(
      (point.y - config_.origin.y) / config_.resolution));
  index->z = static_cast<int>(std::floor(
      (point.z - config_.origin.z) / config_.resolution));
  return inBounds(*index);
}

Point3 ObservationVoxelMap::indexToCenter(const Index &index) const
{
  return {config_.origin.x + (index.x + 0.5) * config_.resolution,
          config_.origin.y + (index.y + 0.5) * config_.resolution,
          config_.origin.z + (index.z + 0.5) * config_.resolution};
}

std::size_t ObservationVoxelMap::address(const Index &index) const
{
  return (static_cast<std::size_t>(index.x) * ny_ + index.y) * nz_ +
         index.z;
}

bool ObservationVoxelMap::inBounds(const Index &index) const
{
  return index.x >= 0 && index.x < nx_ && index.y >= 0 && index.y < ny_ &&
         index.z >= 0 && index.z < nz_;
}

VoxelState ObservationVoxelMap::state(const Cell &cell) const
{
  if (cell.log_odds >= config_.occupied_threshold)
    return VoxelState::OCCUPIED;
  if (cell.log_odds <= config_.free_threshold)
    return VoxelState::FREE;
  return VoxelState::UNKNOWN;
}

VoxelState ObservationVoxelMap::state(const Index &index) const
{
  if (!inBounds(index)) return VoxelState::UNKNOWN;
  return state(cells_[address(index)]);
}

void ObservationVoxelMap::updateCell(const Index &index, int delta)
{
  if (!inBounds(index)) return;
  Cell &cell = cells_[address(index)];
  const VoxelState previous = state(cell);
  const int updated = std::max(
      config_.min_log_odds,
      std::min(config_.max_log_odds,
               static_cast<int>(cell.log_odds) + delta));
  cell.log_odds = static_cast<int8_t>(updated);
  cell.last_observed_epoch = stats_.epoch;
  const VoxelState current = state(cell);
  if (previous == current) return;
  if (previous == VoxelState::FREE && stats_.free_count > 0)
    --stats_.free_count;
  if (previous == VoxelState::OCCUPIED && stats_.occupied_count > 0)
    --stats_.occupied_count;
  if (current == VoxelState::FREE) ++stats_.free_count;
  if (current == VoxelState::OCCUPIED) ++stats_.occupied_count;
}

void ObservationVoxelMap::raycast(const Point3 &origin,
                                  const Point3 &endpoint,
                                  bool mark_endpoint_occupied)
{
  Index current;
  if (!worldToIndex(origin, &current))
  {
    ++stats_.rejected_rays;
    return;
  }

  Index endpoint_index;
  const bool endpoint_inside = worldToIndex(endpoint, &endpoint_index);
  const double delta[3] = {endpoint.x - origin.x, endpoint.y - origin.y,
                           endpoint.z - origin.z};
  const int step[3] = {(delta[0] > 0.0) - (delta[0] < 0.0),
                       (delta[1] > 0.0) - (delta[1] < 0.0),
                       (delta[2] > 0.0) - (delta[2] < 0.0)};
  double t_max[3];
  double t_delta[3];
  const double origin_values[3] = {origin.x, origin.y, origin.z};
  const double map_origin[3] = {config_.origin.x, config_.origin.y,
                                config_.origin.z};
  const int indices[3] = {current.x, current.y, current.z};
  const double infinity = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis)
  {
    if (step[axis] == 0)
    {
      t_max[axis] = infinity;
      t_delta[axis] = infinity;
      continue;
    }
    const int boundary_index = indices[axis] + (step[axis] > 0 ? 1 : 0);
    const double boundary =
        map_origin[axis] + boundary_index * config_.resolution;
    t_max[axis] = (boundary - origin_values[axis]) / delta[axis];
    t_delta[axis] = config_.resolution / std::fabs(delta[axis]);
  }

  const int max_steps = nx_ + ny_ + nz_ + 3;
  for (int iteration = 0; iteration < max_steps; ++iteration)
  {
    if (endpoint_inside && current.x == endpoint_index.x &&
        current.y == endpoint_index.y && current.z == endpoint_index.z)
    {
      updateCell(current, mark_endpoint_occupied ? config_.hit_delta
                                                 : config_.miss_delta);
      ++stats_.integrated_rays;
      return;
    }

    updateCell(current, config_.miss_delta);
    const double next_t = std::min(t_max[0], std::min(t_max[1], t_max[2]));
    if (!std::isfinite(next_t) || next_t > 1.0)
    {
      ++stats_.integrated_rays;
      return;
    }
    const double epsilon = 1e-12;
    if (t_max[0] <= next_t + epsilon)
    {
      current.x += step[0];
      t_max[0] += t_delta[0];
    }
    if (t_max[1] <= next_t + epsilon)
    {
      current.y += step[1];
      t_max[1] += t_delta[1];
    }
    if (t_max[2] <= next_t + epsilon)
    {
      current.z += step[2];
      t_max[2] += t_delta[2];
    }
    if (!inBounds(current))
    {
      ++stats_.integrated_rays;
      return;
    }
  }
  ++stats_.rejected_rays;
}

void ObservationVoxelMap::integrate(const Point3 &sensor_origin,
                                    const std::vector<Point3> &endpoints,
                                    std::size_t max_rays)
{
  ++stats_.epoch;
  if (stats_.epoch == 0) ++stats_.epoch;
  if (!finite(sensor_origin) || endpoints.empty() || max_rays == 0) return;

  const std::size_t stride = std::max<std::size_t>(
      1, (endpoints.size() + max_rays - 1) / max_rays);
  std::size_t sampled = 0;
  for (std::size_t index = 0;
       index < endpoints.size() && sampled < max_rays;
       index += stride, ++sampled)
  {
    const Point3 &raw_endpoint = endpoints[index];
    if (!finite(raw_endpoint))
    {
      ++stats_.rejected_rays;
      continue;
    }
    const double range = distance(sensor_origin, raw_endpoint);
    if (!std::isfinite(range) || range < config_.resolution * 0.5)
    {
      ++stats_.rejected_rays;
      continue;
    }

    Point3 endpoint = raw_endpoint;
    bool mark_occupied = true;
    if (config_.max_ray_length > 0.0 && range > config_.max_ray_length)
    {
      const double scale = config_.max_ray_length / range;
      endpoint.x = sensor_origin.x +
                   (raw_endpoint.x - sensor_origin.x) * scale;
      endpoint.y = sensor_origin.y +
                   (raw_endpoint.y - sensor_origin.y) * scale;
      endpoint.z = sensor_origin.z +
                   (raw_endpoint.z - sensor_origin.z) * scale;
      mark_occupied = false;
    }
    Index unused;
    if (!worldToIndex(endpoint, &unused)) mark_occupied = false;
    raycast(sensor_origin, endpoint, mark_occupied);
  }
}

VoxelState ObservationVoxelMap::stateAt(const Point3 &point) const
{
  Index index;
  return worldToIndex(point, &index) ? state(index) : VoxelState::UNKNOWN;
}

uint32_t ObservationVoxelMap::lastObservedEpoch(const Point3 &point) const
{
  Index index;
  if (!worldToIndex(point, &index)) return 0;
  return cells_[address(index)].last_observed_epoch;
}

void ObservationVoxelMap::boundsForBox(const Point3 &center,
                                       const Point3 &half_extent,
                                       Index *minimum, Index *maximum) const
{
  const Point3 low{center.x - std::max(0.0, half_extent.x),
                   center.y - std::max(0.0, half_extent.y),
                   center.z - std::max(0.0, half_extent.z)};
  const Point3 high{center.x + std::max(0.0, half_extent.x),
                    center.y + std::max(0.0, half_extent.y),
                    center.z + std::max(0.0, half_extent.z)};
  minimum->x = std::max(0, static_cast<int>(std::floor(
      (low.x - config_.origin.x) / config_.resolution)));
  minimum->y = std::max(0, static_cast<int>(std::floor(
      (low.y - config_.origin.y) / config_.resolution)));
  minimum->z = std::max(0, static_cast<int>(std::floor(
      (low.z - config_.origin.z) / config_.resolution)));
  maximum->x = std::min(nx_ - 1, static_cast<int>(std::floor(
      (high.x - config_.origin.x) / config_.resolution)));
  maximum->y = std::min(ny_ - 1, static_cast<int>(std::floor(
      (high.y - config_.origin.y) / config_.resolution)));
  maximum->z = std::min(nz_ - 1, static_cast<int>(std::floor(
      (high.z - config_.origin.z) / config_.resolution)));
}

std::vector<Point3> ObservationVoxelMap::pointsWithState(
    const Point3 &center, const Point3 &half_extent,
    VoxelState requested, std::size_t limit) const
{
  std::vector<Point3> result;
  if (limit == 0) return result;
  Index minimum;
  Index maximum;
  boundsForBox(center, half_extent, &minimum, &maximum);
  result.reserve(std::min<std::size_t>(limit, 4096));
  for (int x = minimum.x; x <= maximum.x; ++x)
    for (int y = minimum.y; y <= maximum.y; ++y)
      for (int z = minimum.z; z <= maximum.z; ++z)
      {
        const Index index{x, y, z};
        if (state(index) != requested) continue;
        result.push_back(indexToCenter(index));
        if (result.size() >= limit) return result;
      }
  return result;
}

std::vector<Point3> ObservationVoxelMap::occupiedPoints(
    const Point3 &center, const Point3 &half_extent,
    std::size_t limit) const
{
  return pointsWithState(center, half_extent, VoxelState::OCCUPIED, limit);
}

std::vector<Point3> ObservationVoxelMap::freePoints(
    const Point3 &center, const Point3 &half_extent,
    std::size_t limit) const
{
  return pointsWithState(center, half_extent, VoxelState::FREE, limit);
}

std::vector<Point3> ObservationVoxelMap::unknownBoundaryPoints(
    const Point3 &center, const Point3 &half_extent,
    std::size_t limit) const
{
  std::vector<Point3> result;
  if (limit == 0) return result;
  Index minimum;
  Index maximum;
  boundsForBox(center, half_extent, &minimum, &maximum);
  result.reserve(std::min<std::size_t>(limit, 4096));
  constexpr int neighbors[6][3] = {
      {1, 0, 0}, {-1, 0, 0}, {0, 1, 0},
      {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (int x = minimum.x; x <= maximum.x; ++x)
    for (int y = minimum.y; y <= maximum.y; ++y)
      for (int z = minimum.z; z <= maximum.z; ++z)
      {
        const Index index{x, y, z};
        if (state(index) != VoxelState::UNKNOWN) continue;
        bool next_to_free = false;
        for (const auto &offset : neighbors)
        {
          const Index neighbor{x + offset[0], y + offset[1], z + offset[2]};
          if (inBounds(neighbor) && state(neighbor) == VoxelState::FREE)
          {
            next_to_free = true;
            break;
          }
        }
        if (!next_to_free) continue;
        result.push_back(indexToCenter(index));
        if (result.size() >= limit) return result;
      }
  return result;
}

std::size_t ObservationVoxelMap::memoryBytes() const
{
  return cells_.capacity() * sizeof(Cell);
}

}  // namespace daib_global_map
