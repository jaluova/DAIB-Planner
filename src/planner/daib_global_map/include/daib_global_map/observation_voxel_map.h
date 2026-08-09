#ifndef DAIB_GLOBAL_MAP_OBSERVATION_VOXEL_MAP_H_
#define DAIB_GLOBAL_MAP_OBSERVATION_VOXEL_MAP_H_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace daib_global_map
{

struct Point3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct MapConfig
{
  double resolution = 0.25;
  Point3 origin{-20.0, -20.0, -2.0};
  Point3 size{40.0, 40.0, 8.0};
  double max_ray_length = 12.0;
  int hit_delta = 2;
  int miss_delta = -1;
  int min_log_odds = -5;
  int max_log_odds = 5;
  int occupied_threshold = 2;
  int free_threshold = -1;
  std::size_t max_voxels = 25000000;
};

enum class VoxelState
{
  UNKNOWN,
  FREE,
  OCCUPIED
};

struct MapStats
{
  std::size_t voxel_count = 0;
  std::size_t free_count = 0;
  std::size_t occupied_count = 0;
  std::size_t integrated_rays = 0;
  std::size_t rejected_rays = 0;
  uint32_t epoch = 0;
};

class ObservationVoxelMap
{
public:
  explicit ObservationVoxelMap(const MapConfig &config);

  void integrate(const Point3 &sensor_origin,
                 const std::vector<Point3> &endpoints,
                 std::size_t max_rays);

  VoxelState stateAt(const Point3 &point) const;
  uint32_t lastObservedEpoch(const Point3 &point) const;

  std::vector<Point3> occupiedPoints(const Point3 &center,
                                     const Point3 &half_extent,
                                     std::size_t limit) const;
  std::vector<Point3> freePoints(const Point3 &center,
                                 const Point3 &half_extent,
                                 std::size_t limit) const;
  std::vector<Point3> unknownBoundaryPoints(
      const Point3 &center, const Point3 &half_extent,
      std::size_t limit) const;

  const MapConfig &config() const { return config_; }
  const MapStats &stats() const { return stats_; }
  std::size_t memoryBytes() const;

private:
  struct Cell
  {
    int8_t log_odds = 0;
    uint8_t reserved[3] = {0, 0, 0};
    uint32_t last_observed_epoch = 0;
  };

  struct Index
  {
    int x = 0;
    int y = 0;
    int z = 0;
  };

  MapConfig config_;
  int nx_ = 0;
  int ny_ = 0;
  int nz_ = 0;
  std::vector<Cell> cells_;
  MapStats stats_;

  bool worldToIndex(const Point3 &point, Index *index) const;
  Point3 indexToCenter(const Index &index) const;
  std::size_t address(const Index &index) const;
  bool inBounds(const Index &index) const;
  VoxelState state(const Cell &cell) const;
  VoxelState state(const Index &index) const;
  void updateCell(const Index &index, int delta);
  void raycast(const Point3 &origin, const Point3 &endpoint,
               bool mark_endpoint_occupied);
  void boundsForBox(const Point3 &center, const Point3 &half_extent,
                    Index *minimum, Index *maximum) const;
  std::vector<Point3> pointsWithState(const Point3 &center,
                                      const Point3 &half_extent,
                                      VoxelState requested,
                                      std::size_t limit) const;
};

}  // namespace daib_global_map

#endif
