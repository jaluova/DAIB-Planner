#include <gtest/gtest.h>

#include <cmath>

#include <daib_ego_bridge/planning_cloud_px4_bridge_core.h>

namespace
{
constexpr double kPi = 3.14159265358979323846;
}

TEST(PlanningCloudPx4BridgeCore, InterpolatesPositionAndOrientation)
{
  daib_ego_bridge::PoseBuffer poses;
  daib_ego_bridge::TimedPose first;
  first.stamp = 1.0;
  daib_ego_bridge::TimedPose second;
  second.stamp = 1.1;
  second.position = Eigen::Vector3d(1.0, 2.0, 3.0);
  second.orientation = Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ());
  poses.push_back(first);
  poses.push_back(second);

  daib_ego_bridge::TimedPose result;
  EXPECT_EQ(daib_ego_bridge::InterpolationStatus::OK,
            daib_ego_bridge::interpolatePose(poses, 1.05, 0.15, &result));
  EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(0.5, 1.0, 1.5),
                                       1e-12));
  EXPECT_NEAR(kPi / 4.0, daib_ego_bridge::yaw(result.orientation), 1e-12);
}

TEST(PlanningCloudPx4BridgeCore, RequiresBracketAndRejectsLargeGap)
{
  daib_ego_bridge::PoseBuffer poses;
  daib_ego_bridge::TimedPose first;
  first.stamp = 2.0;
  daib_ego_bridge::TimedPose second;
  second.stamp = 2.2;
  poses.push_back(first);
  poses.push_back(second);
  daib_ego_bridge::TimedPose result;

  EXPECT_EQ(daib_ego_bridge::InterpolationStatus::NOT_BRACKETED,
            daib_ego_bridge::interpolatePose(poses, 1.9, 0.15, &result));
  EXPECT_EQ(daib_ego_bridge::InterpolationStatus::GAP_TOO_LARGE,
            daib_ego_bridge::interpolatePose(poses, 2.1, 0.15, &result));
}

TEST(PlanningCloudPx4BridgeCore, AppliesFullThreeDimensionalTransform)
{
  daib_ego_bridge::TimedPose pose;
  pose.position = Eigen::Vector3d(10.0, 0.0, 0.0);
  pose.orientation = Eigen::AngleAxisd(kPi / 2.0,
                                       Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d transformed = daib_ego_bridge::transformLidarPoint(
      pose, Eigen::Quaterniond::Identity(),
      Eigen::Vector3d(0.05, 0.0, 0.095),
      Eigen::Vector3d(1.0, 0.0, 0.0));
  EXPECT_TRUE(transformed.isApprox(Eigen::Vector3d(10.0, 1.05, 0.095),
                                   1e-12));
}

TEST(PlanningCloudPx4BridgeCore, DetectsPositionAndYawJumps)
{
  daib_ego_bridge::TimedPose previous;
  daib_ego_bridge::TimedPose current;
  current.position.x() = 0.51;
  EXPECT_TRUE(daib_ego_bridge::poseJumped(previous, current, 0.5,
                                         30.0 * kPi / 180.0));

  current.position.setZero();
  current.orientation = Eigen::AngleAxisd(31.0 * kPi / 180.0,
                                          Eigen::Vector3d::UnitZ());
  EXPECT_TRUE(daib_ego_bridge::poseJumped(previous, current, 0.5,
                                         30.0 * kPi / 180.0));
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
