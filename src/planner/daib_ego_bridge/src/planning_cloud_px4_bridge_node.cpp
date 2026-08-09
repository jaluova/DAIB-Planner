#include <daib_ego_bridge/planning_cloud_px4_bridge_core.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/StdVector>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

namespace daib_ego_bridge
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

bool finite(const geometry_msgs::Point &point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

bool finite(const geometry_msgs::Quaternion &orientation)
{
  return std::isfinite(orientation.x) && std::isfinite(orientation.y) &&
         std::isfinite(orientation.z) && std::isfinite(orientation.w);
}

}  // namespace

class PlanningCloudPx4Bridge
{
public:
  PlanningCloudPx4Bridge()
      : private_nh_("~")
  {
    loadParameters();

    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_cloud_topic_, 1);
    origin_pub_ =
        nh_.advertise<geometry_msgs::PointStamped>(output_origin_topic_, 1);
    valid_pub_ = nh_.advertise<std_msgs::Bool>(valid_topic_, 1, true);
    state_pub_ = nh_.advertise<std_msgs::String>(state_topic_, 1, true);
    odom_sub_ = nh_.subscribe(odom_topic_, 200,
                              &PlanningCloudPx4Bridge::odomCallback, this,
                              ros::TransportHints().tcpNoDelay());
    cloud_sub_ = nh_.subscribe(cloud_topic_, 10,
                               &PlanningCloudPx4Bridge::cloudCallback, this,
                               ros::TransportHints().tcpNoDelay());
    watchdog_timer_ = nh_.createWallTimer(
        ros::WallDuration(0.02), &PlanningCloudPx4Bridge::watchdogCallback,
        this);

    setState("WAIT_ODOM", true);
    ROS_INFO_STREAM("PX4 planning-cloud bridge: " << cloud_topic_ << " + "
                    << odom_topic_ << " -> " << output_cloud_topic_);
  }

private:
  struct PendingCloud
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    ros::Time stamp;
    ros::WallTime received;
    std::vector<Eigen::Vector3d,
                Eigen::aligned_allocator<Eigen::Vector3d>> points;
  };

  void loadParameters()
  {
    private_nh_.param("cloud_topic", cloud_topic_,
                      std::string("/daib_slam/planning_cloud_lidar"));
    private_nh_.param("odom_topic", odom_topic_,
                      std::string("/iris_0/mavros/local_position/odom"));
    private_nh_.param("output_cloud_topic", output_cloud_topic_,
                      std::string("/daib_px4/planning_cloud"));
    private_nh_.param("output_origin_topic", output_origin_topic_,
                      std::string("/daib_px4/planning_origin"));
    private_nh_.param("valid_topic", valid_topic_,
                      std::string("/daib_px4/planning_input_valid"));
    private_nh_.param("state_topic", state_topic_,
                      std::string("/daib_px4/planning_input_state"));
    private_nh_.param("lidar_frame", lidar_frame_,
                      std::string("laser_livox"));
    private_nh_.param("map_frame", map_frame_, std::string("map"));
    private_nh_.param("base_frame", base_frame_,
                      std::string("base_link"));
    private_nh_.param("odom_cache_duration_s", odom_cache_duration_s_, 2.0);
    private_nh_.param("max_odom_interval_s", max_odom_interval_s_, 0.15);
    private_nh_.param("cloud_wait_timeout_s", cloud_wait_timeout_s_, 0.50);
    private_nh_.param("stale_input_timeout_s", stale_input_timeout_s_, 0.50);
    private_nh_.param("max_position_jump_m", max_position_jump_m_, 0.5);
    double max_yaw_jump_deg = 30.0;
    private_nh_.param("max_yaw_jump_deg", max_yaw_jump_deg, 30.0);
    max_yaw_jump_rad_ = max_yaw_jump_deg * kPi / 180.0;

    std::vector<double> translation{0.05, 0.0, 0.095};
    std::vector<double> rotation{1.0, 0.0, 0.0,
                                 0.0, 1.0, 0.0,
                                 0.0, 0.0, 1.0};
    private_nh_.getParam("base_link_to_lidar/translation", translation);
    private_nh_.getParam("base_link_to_lidar/rotation", rotation);
    if (translation.size() != 3 || rotation.size() != 9)
      throw std::runtime_error(
          "base_link_to_lidar requires 3 translation and 9 rotation values; "
          "received " + std::to_string(translation.size()) + " and " +
          std::to_string(rotation.size()));
    base_t_lidar_ =
        Eigen::Vector3d(translation[0], translation[1], translation[2]);
    Eigen::Matrix3d base_R_lidar_matrix;
    base_R_lidar_matrix << rotation[0], rotation[1], rotation[2],
        rotation[3], rotation[4], rotation[5], rotation[6], rotation[7],
        rotation[8];
    base_R_lidar_ = Eigen::Quaterniond(base_R_lidar_matrix).normalized();

    odom_cache_duration_s_ = std::max(0.1, odom_cache_duration_s_);
    max_odom_interval_s_ = std::max(0.001, max_odom_interval_s_);
    cloud_wait_timeout_s_ = std::max(0.01, cloud_wait_timeout_s_);
    stale_input_timeout_s_ = std::max(0.01, stale_input_timeout_s_);
    max_position_jump_m_ = std::max(0.0, max_position_jump_m_);
    max_yaw_jump_rad_ = std::max(0.0, max_yaw_jump_rad_);
  }

  void setState(const std::string &state, const bool force = false)
  {
    if (!force && state == state_)
      return;
    state_ = state;
    std_msgs::String state_message;
    state_message.data = state;
    state_pub_.publish(state_message);
    std_msgs::Bool valid_message;
    valid_message.data = state == "NORMAL";
    valid_pub_.publish(valid_message);
  }

  void odomCallback(const nav_msgs::OdometryConstPtr &message)
  {
    if (message->header.frame_id != map_frame_ ||
        message->child_frame_id != base_frame_)
    {
      setState("INVALID_FRAME");
      ROS_ERROR_THROTTLE(1.0,
                         "Reject odom frames '%s' -> '%s'; expected '%s' -> '%s'.",
                         message->header.frame_id.c_str(),
                         message->child_frame_id.c_str(), map_frame_.c_str(),
                         base_frame_.c_str());
      return;
    }
    if (message->header.stamp.isZero())
    {
      setState("INVALID_STAMP");
      return;
    }
    if (!finite(message->pose.pose.position) ||
        !finite(message->pose.pose.orientation))
    {
      setState("INVALID_FRAME");
      return;
    }

    TimedPose pose;
    pose.stamp = message->header.stamp.toSec();
    pose.position = Eigen::Vector3d(message->pose.pose.position.x,
                                    message->pose.pose.position.y,
                                    message->pose.pose.position.z);
    pose.orientation = Eigen::Quaterniond(
        message->pose.pose.orientation.w, message->pose.pose.orientation.x,
        message->pose.pose.orientation.y, message->pose.pose.orientation.z);
    if (!std::isfinite(pose.orientation.norm()) ||
        pose.orientation.norm() < 1e-9)
    {
      setState("INVALID_FRAME");
      return;
    }
    pose.orientation.normalize();

    if (!odom_buffer_.empty() && pose.stamp <= odom_buffer_.back().stamp)
    {
      setState("INVALID_STAMP");
      return;
    }
    if (!odom_buffer_.empty() &&
        poseJumped(odom_buffer_.back(), pose, max_position_jump_m_,
                   max_yaw_jump_rad_))
    {
      odom_buffer_.clear();
      pending_clouds_.clear();
      odom_buffer_.push_back(pose);
      last_odom_receive_wall_ = ros::WallTime::now();
      setState("ODOM_JUMP");
      return;
    }

    odom_buffer_.push_back(pose);
    last_odom_receive_wall_ = ros::WallTime::now();
    while (odom_buffer_.size() > 1 &&
           odom_buffer_.back().stamp - odom_buffer_.front().stamp >
               odom_cache_duration_s_)
      odom_buffer_.pop_front();

    if (!ever_published_ && pending_clouds_.empty())
      setState("WAIT_CLOUD");
    processPendingClouds();
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &message)
  {
    if (message->header.frame_id != lidar_frame_)
    {
      setState("INVALID_FRAME");
      return;
    }
    if (message->header.stamp.isZero() ||
        (!last_cloud_stamp_.isZero() &&
         message->header.stamp <= last_cloud_stamp_))
    {
      setState("INVALID_STAMP");
      return;
    }

    PendingCloud pending;
    pending.stamp = message->header.stamp;
    pending.received = ros::WallTime::now();
    try
    {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      for (; x != x.end(); ++x, ++y, ++z)
      {
        if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z))
          pending.points.emplace_back(*x, *y, *z);
      }
    }
    catch (const std::runtime_error &error)
    {
      ROS_ERROR_THROTTLE(1.0, "Reject malformed cloud: %s", error.what());
      setState("INVALID_FRAME");
      return;
    }

    last_cloud_stamp_ = message->header.stamp;
    if (pending.points.empty())
    {
      setState("EMPTY_CLOUD");
      return;
    }
    pending_clouds_.push_back(std::move(pending));
    processPendingClouds();
  }

  void processPendingClouds()
  {
    while (!pending_clouds_.empty())
    {
      const PendingCloud &cloud = pending_clouds_.front();
      if (odom_buffer_.size() < 2)
      {
        if (!ever_published_)
          setState("WAIT_ODOM");
        return;
      }
      if (cloud.stamp.toSec() > odom_buffer_.back().stamp)
        return;
      if (cloud.stamp.toSec() < odom_buffer_.front().stamp)
      {
        setState("ODOM_GAP");
        pending_clouds_.pop_front();
        continue;
      }

      TimedPose interpolated;
      const InterpolationStatus interpolation = interpolatePose(
          odom_buffer_, cloud.stamp.toSec(), max_odom_interval_s_,
          &interpolated);
      if (interpolation == InterpolationStatus::NOT_BRACKETED)
        return;
      if (interpolation == InterpolationStatus::GAP_TOO_LARGE)
      {
        setState("ODOM_GAP");
        pending_clouds_.pop_front();
        continue;
      }

      publishCloud(cloud, interpolated);
      pending_clouds_.pop_front();
    }
  }

  void publishCloud(const PendingCloud &cloud, const TimedPose &pose)
  {
    sensor_msgs::PointCloud2 output;
    output.header.stamp = cloud.stamp;
    output.header.frame_id = map_frame_;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(cloud.points.size());
    sensor_msgs::PointCloud2Iterator<float> x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> z(output, "z");
    for (const Eigen::Vector3d &point_lidar : cloud.points)
    {
      const Eigen::Vector3d point_map = transformLidarPoint(
          pose, base_R_lidar_, base_t_lidar_, point_lidar);
      *x = static_cast<float>(point_map.x());
      *y = static_cast<float>(point_map.y());
      *z = static_cast<float>(point_map.z());
      ++x;
      ++y;
      ++z;
    }
    output.is_dense = true;
    cloud_pub_.publish(output);

    const Eigen::Vector3d origin_map = transformLidarPoint(
        pose, base_R_lidar_, base_t_lidar_, Eigen::Vector3d::Zero());
    geometry_msgs::PointStamped origin;
    origin.header = output.header;
    origin.point.x = origin_map.x();
    origin.point.y = origin_map.y();
    origin.point.z = origin_map.z();
    origin_pub_.publish(origin);
    last_cloud_publish_wall_ = ros::WallTime::now();
    ever_published_ = true;
    setState("NORMAL");
  }

  void watchdogCallback(const ros::WallTimerEvent &)
  {
    const ros::WallTime now = ros::WallTime::now();
    while (!pending_clouds_.empty() &&
           (now - pending_clouds_.front().received).toSec() >
               cloud_wait_timeout_s_)
    {
      pending_clouds_.pop_front();
      setState("ODOM_GAP");
    }

    if (!ever_published_)
      return;
    const bool odom_stale = last_odom_receive_wall_.isZero() ||
                            (now - last_odom_receive_wall_).toSec() >
                                stale_input_timeout_s_;
    const bool cloud_stale = last_cloud_publish_wall_.isZero() ||
                             (now - last_cloud_publish_wall_).toSec() >
                                 stale_input_timeout_s_;
    if (odom_stale || cloud_stale)
      setState("STALE_INPUT");
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Publisher cloud_pub_;
  ros::Publisher origin_pub_;
  ros::Publisher valid_pub_;
  ros::Publisher state_pub_;
  ros::WallTimer watchdog_timer_;

  std::string cloud_topic_;
  std::string odom_topic_;
  std::string output_cloud_topic_;
  std::string output_origin_topic_;
  std::string valid_topic_;
  std::string state_topic_;
  std::string lidar_frame_;
  std::string map_frame_;
  std::string base_frame_;
  std::string state_;
  double odom_cache_duration_s_ = 2.0;
  double max_odom_interval_s_ = 0.15;
  double cloud_wait_timeout_s_ = 0.50;
  double stale_input_timeout_s_ = 0.50;
  double max_position_jump_m_ = 0.5;
  double max_yaw_jump_rad_ = kPi / 6.0;
  Eigen::Vector3d base_t_lidar_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond base_R_lidar_ = Eigen::Quaterniond::Identity();
  PoseBuffer odom_buffer_;
  std::deque<PendingCloud, Eigen::aligned_allocator<PendingCloud>>
      pending_clouds_;
  ros::Time last_cloud_stamp_;
  ros::WallTime last_odom_receive_wall_;
  ros::WallTime last_cloud_publish_wall_;
  bool ever_published_ = false;
};

}  // namespace daib_ego_bridge

int main(int argc, char **argv)
{
  ros::init(argc, argv, "planning_cloud_px4_bridge");
  try
  {
    daib_ego_bridge::PlanningCloudPx4Bridge bridge;
    ros::spin();
  }
  catch (const std::exception &error)
  {
    std::cerr << "Failed to start planning-cloud bridge: " << error.what()
              << std::endl;
    ROS_FATAL("Failed to start planning-cloud bridge: %s", error.what());
    return 1;
  }
  catch (...)
  {
    std::cerr << "Failed to start planning-cloud bridge: unknown exception"
              << std::endl;
    ROS_FATAL("Failed to start planning-cloud bridge: unknown exception");
    return 1;
  }
  return 0;
}
