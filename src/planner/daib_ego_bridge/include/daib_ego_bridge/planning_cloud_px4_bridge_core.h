#ifndef DAIB_EGO_BRIDGE_PLANNING_CLOUD_PX4_BRIDGE_CORE_H_
#define DAIB_EGO_BRIDGE_PLANNING_CLOUD_PX4_BRIDGE_CORE_H_

#include <deque>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/StdVector>

namespace daib_ego_bridge
{

struct TimedPose
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double stamp = 0.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

using PoseBuffer =
    std::deque<TimedPose, Eigen::aligned_allocator<TimedPose>>;

enum class InterpolationStatus
{
  OK,
  NOT_BRACKETED,
  GAP_TOO_LARGE
};

InterpolationStatus interpolatePose(const PoseBuffer &poses,
                                    double stamp,
                                    double max_interval,
                                    TimedPose *result);

Eigen::Vector3d transformLidarPoint(
    const TimedPose &map_T_base,
    const Eigen::Quaterniond &base_R_lidar,
    const Eigen::Vector3d &base_t_lidar,
    const Eigen::Vector3d &point_lidar);

double yaw(const Eigen::Quaterniond &orientation);

bool poseJumped(const TimedPose &previous,
                const TimedPose &current,
                double max_position_jump,
                double max_yaw_jump_rad);

}  // namespace daib_ego_bridge

#endif
