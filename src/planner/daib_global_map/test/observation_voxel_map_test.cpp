#include "daib_global_map/observation_voxel_map.h"

#include <gtest/gtest.h>

namespace daib_global_map
{
namespace
{

MapConfig testConfig()
{
  MapConfig config;
  config.resolution = 1.0;
  config.origin = {0.0, 0.0, 0.0};
  config.size = {10.0, 6.0, 4.0};
  config.max_ray_length = 20.0;
  return config;
}

TEST(ObservationVoxelMap, RayMarksFreeSpaceAndOccupiedEndpoint)
{
  ObservationVoxelMap map(testConfig());
  map.integrate({0.5, 1.5, 1.5}, {{4.5, 1.5, 1.5}}, 10);

  EXPECT_EQ(VoxelState::FREE, map.stateAt({1.5, 1.5, 1.5}));
  EXPECT_EQ(VoxelState::FREE, map.stateAt({3.5, 1.5, 1.5}));
  EXPECT_EQ(VoxelState::OCCUPIED, map.stateAt({4.5, 1.5, 1.5}));
  EXPECT_EQ(1U, map.stats().occupied_count);
}

TEST(ObservationVoxelMap, MissingObservationDoesNotEraseObstacle)
{
  ObservationVoxelMap map(testConfig());
  map.integrate({0.5, 1.5, 1.5}, {{4.5, 1.5, 1.5}}, 10);
  map.integrate({0.5, 1.5, 1.5}, {}, 10);

  EXPECT_EQ(VoxelState::OCCUPIED, map.stateAt({4.5, 1.5, 1.5}));
}

TEST(ObservationVoxelMap, RepeatedFreeRayClearsOldObstacle)
{
  ObservationVoxelMap map(testConfig());
  map.integrate({0.5, 1.5, 1.5}, {{4.5, 1.5, 1.5}}, 10);
  for (int iteration = 0; iteration < 3; ++iteration)
    map.integrate({0.5, 1.5, 1.5}, {{7.5, 1.5, 1.5}}, 10);

  EXPECT_EQ(VoxelState::FREE, map.stateAt({4.5, 1.5, 1.5}));
}

TEST(ObservationVoxelMap, UnknownBoundarySurroundsObservedFreeRay)
{
  ObservationVoxelMap map(testConfig());
  map.integrate({0.5, 1.5, 1.5}, {{4.5, 1.5, 1.5}}, 10);
  const auto boundary = map.unknownBoundaryPoints(
      {5.0, 3.0, 2.0}, {5.0, 3.0, 2.0}, 1000);

  EXPECT_FALSE(boundary.empty());
  bool found_side_boundary = false;
  for (const Point3 &point : boundary)
    if (point.x == 2.5 && point.y == 2.5 && point.z == 1.5)
      found_side_boundary = true;
  EXPECT_TRUE(found_side_boundary);
}

TEST(ObservationVoxelMap, RayBudgetBoundsWork)
{
  ObservationVoxelMap map(testConfig());
  std::vector<Point3> endpoints(100, Point3{4.5, 1.5, 1.5});
  map.integrate({0.5, 1.5, 1.5}, endpoints, 8);
  EXPECT_LE(map.stats().integrated_rays, 8U);
}

}  // namespace
}  // namespace daib_global_map

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
