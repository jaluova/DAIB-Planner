#include <daib_ego_bridge/planning_cloud_px4_bridge_core.h>

#include <algorithm>
#include <cmath>

namespace daib_ego_bridge
{

InterpolationStatus interpolatePose(const PoseBuffer &poses,
                                    const double stamp,
                                    const double max_interval,
                                    TimedPose *result)
{
  if (result == nullptr || poses.size() < 2 || stamp < poses.front().stamp ||
      stamp > poses.back().stamp)
    return InterpolationStatus::NOT_BRACKETED;

  const auto upper = std::lower_bound(
      poses.begin(), poses.end(), stamp,
      [](const TimedPose &pose, const double query_stamp) {
        return pose.stamp < query_stamp;
      });
  if (upper == poses.end() || upper == poses.begin())
    return InterpolationStatus::NOT_BRACKETED;

  const auto lower = std::prev(upper);
  const double interval = upper->stamp - lower->stamp;
  if (!(interval > 0.0) || interval > max_interval)
    return InterpolationStatus::GAP_TOO_LARGE;

  const double alpha = (stamp - lower->stamp) / interval;
  result->stamp = stamp;
  result->position =
      lower->position + alpha * (upper->position - lower->position);
  result->orientation =
      lower->orientation.slerp(alpha, upper->orientation).normalized();
  return InterpolationStatus::OK;
}

Eigen::Vector3d transformLidarPoint(
    const TimedPose &map_T_base,
    const Eigen::Quaterniond &base_R_lidar,
    const Eigen::Vector3d &base_t_lidar,
    const Eigen::Vector3d &point_lidar)
{
  return map_T_base.orientation *
             (base_R_lidar * point_lidar + base_t_lidar) +
         map_T_base.position;
}

double yaw(const Eigen::Quaterniond &orientation)
{
  const Eigen::Quaterniond q = orientation.normalized();
  const double sin_yaw = 2.0 * (q.w() * q.z() + q.x() * q.y());
  const double cos_yaw =
      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
  return std::atan2(sin_yaw, cos_yaw);
}

bool poseJumped(const TimedPose &previous,
                const TimedPose &current,
                const double max_position_jump,
                const double max_yaw_jump_rad)
{
  if ((current.position - previous.position).norm() > max_position_jump)
    return true;

  const double raw_yaw_delta = yaw(current.orientation) -
                               yaw(previous.orientation);
  const double yaw_delta =
      std::abs(std::atan2(std::sin(raw_yaw_delta), std::cos(raw_yaw_delta)));
  return yaw_delta > max_yaw_jump_rad;
}

}  // namespace daib_ego_bridge
