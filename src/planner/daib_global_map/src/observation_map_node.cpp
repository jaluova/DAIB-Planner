#include "daib_global_map/observation_voxel_map.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt64MultiArray.h>

namespace daib_global_map
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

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

double quaternionAngularDistance(const geometry_msgs::Quaternion &left,
                                 const geometry_msgs::Quaternion &right)
{
  const double left_norm = std::sqrt(
      left.w * left.w + left.x * left.x + left.y * left.y + left.z * left.z);
  const double right_norm = std::sqrt(right.w * right.w + right.x * right.x +
                                      right.y * right.y + right.z * right.z);
  if (!std::isfinite(left_norm) || !std::isfinite(right_norm) ||
      left_norm < 1e-9 || right_norm < 1e-9)
    throw std::runtime_error("invalid odometry quaternion");
  const double dot = std::fabs(
      (left.w * right.w + left.x * right.x + left.y * right.y +
       left.z * right.z) /
      (left_norm * right_norm));
  return 2.0 * std::acos(std::max(0.0, std::min(1.0, dot)));
}

Point3 rotateByQuaternion(const geometry_msgs::Quaternion &q_message,
                          const Point3 &point)
{
  double w = q_message.w;
  double x = q_message.x;
  double y = q_message.y;
  double z = q_message.z;
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (!std::isfinite(norm) || norm < 1e-9)
    throw std::runtime_error("invalid odometry quaternion");
  w /= norm;
  x /= norm;
  y /= norm;
  z /= norm;
  const double tx = 2.0 * (y * point.z - z * point.y);
  const double ty = 2.0 * (z * point.x - x * point.z);
  const double tz = 2.0 * (x * point.y - y * point.x);
  return {point.x + w * tx + (y * tz - z * ty),
          point.y + w * ty + (z * tx - x * tz),
          point.z + w * tz + (x * ty - y * tx)};
}

sensor_msgs::PointCloud2 makeCloud(const std::vector<Point3> &points,
                                   const std::string &frame,
                                   const ros::Time &stamp)
{
  sensor_msgs::PointCloud2 message;
  message.header.frame_id = frame;
  message.header.stamp = stamp;
  sensor_msgs::PointCloud2Modifier modifier(message);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(message, "x");
  sensor_msgs::PointCloud2Iterator<float> y(message, "y");
  sensor_msgs::PointCloud2Iterator<float> z(message, "z");
  for (const Point3 &point : points)
  {
    *x = static_cast<float>(point.x);
    *y = static_cast<float>(point.y);
    *z = static_cast<float>(point.z);
    ++x;
    ++y;
    ++z;
  }
  message.is_dense = true;
  return message;
}

}  // namespace

class ObservationMapNode
{
public:
  ObservationMapNode() : private_nh_("~")
  {
    loadParameters();
    map_.reset(new ObservationVoxelMap(map_config_));

    occupied_pub_ =
        nh_.advertise<sensor_msgs::PointCloud2>(occupied_topic_, 1);
    boundary_pub_ =
        nh_.advertise<sensor_msgs::PointCloud2>(boundary_topic_, 1);
    free_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(free_topic_, 1);
    cost_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(cost_topic_, 1);
    state_pub_ = nh_.advertise<std_msgs::String>(state_topic_, 1, true);
    stats_pub_ =
        nh_.advertise<std_msgs::UInt64MultiArray>(stats_topic_, 1, true);

    cloud_sub_ = nh_.subscribe(cloud_topic_, 1,
                               &ObservationMapNode::cloudCallback, this,
                               ros::TransportHints().tcpNoDelay());
    if (use_origin_topic_)
      origin_sub_ = nh_.subscribe(origin_topic_, 20,
                                  &ObservationMapNode::originCallback, this,
                                  ros::TransportHints().tcpNoDelay());
    else
      odom_sub_ = nh_.subscribe(odom_topic_, 100,
                                &ObservationMapNode::odomCallback, this,
                                ros::TransportHints().tcpNoDelay());

    publish_timer_ = nh_.createWallTimer(
        ros::WallDuration(1.0 / publish_rate_hz_),
        &ObservationMapNode::publishCallback, this);
    watchdog_timer_ = nh_.createWallTimer(
        ros::WallDuration(0.05), &ObservationMapNode::watchdogCallback, this);
    setState("WAIT_INPUT", true);

    ROS_INFO_STREAM("Observation map '" << ros::this_node::getName()
                    << "': " << input_frame_ << " -> " << map_frame_
                    << ", voxels=" << map_->stats().voxel_count
                    << ", storage=" << map_->memoryBytes() / (1024.0 * 1024.0)
                    << " MiB");
  }

private:
  struct TimedOrigin
  {
    ros::Time stamp;
    Point3 point;
  };

  struct PendingCloud
  {
    ros::Time stamp;
    ros::WallTime received;
    std::vector<Point3> points;
  };

  void loadParameters()
  {
    private_nh_.param("cloud_topic", cloud_topic_,
                      std::string("/cloud_registered"));
    private_nh_.param("origin_topic", origin_topic_,
                      std::string("/daib_slam/sensor_origin"));
    private_nh_.param("odom_topic", odom_topic_,
                      std::string("/aft_mapped_to_init"));
    private_nh_.param("use_origin_topic", use_origin_topic_, false);
    private_nh_.param("input_frame", input_frame_, std::string("camera_init"));
    private_nh_.param("map_frame", map_frame_, std::string("camera_init"));
    private_nh_.param("expected_odom_child_frame", expected_odom_child_frame_,
                      std::string(""));

    private_nh_.param("resolution", map_config_.resolution, 0.25);
    private_nh_.param("map_origin_x", map_config_.origin.x, -20.0);
    private_nh_.param("map_origin_y", map_config_.origin.y, -20.0);
    private_nh_.param("map_origin_z", map_config_.origin.z, -1.0);
    private_nh_.param("map_size_x", map_config_.size.x, 40.0);
    private_nh_.param("map_size_y", map_config_.size.y, 40.0);
    private_nh_.param("map_size_z", map_config_.size.z, 8.0);
    private_nh_.param("max_ray_length", map_config_.max_ray_length, 12.0);
    int max_voxels = 25000000;
    private_nh_.param("max_voxels", max_voxels, max_voxels);
    map_config_.max_voxels = static_cast<std::size_t>(std::max(1, max_voxels));

    int max_rays = 1024;
    int max_output_points = 60000;
    int max_free_points = 20000;
    private_nh_.param("max_rays_per_update", max_rays, max_rays);
    private_nh_.param("max_output_points", max_output_points,
                      max_output_points);
    private_nh_.param("max_free_points", max_free_points, max_free_points);
    max_rays_per_update_ = static_cast<std::size_t>(std::max(1, max_rays));
    max_output_points_ =
        static_cast<std::size_t>(std::max(1, max_output_points));
    max_free_points_ = static_cast<std::size_t>(std::max(1, max_free_points));

    private_nh_.param("map_update_rate_hz", map_update_rate_hz_, 10.0);
    private_nh_.param("publish_rate_hz", publish_rate_hz_, 10.0);
    private_nh_.param("sync_tolerance_s", sync_tolerance_s_, 0.02);
    private_nh_.param("input_timeout_s", input_timeout_s_, 0.5);
    private_nh_.param("latch_on_odom_discontinuity",
                      latch_on_odom_discontinuity_, false);
    private_nh_.param("max_odom_position_jump_m", max_odom_position_jump_m_,
                      2.0);
    double max_odom_orientation_jump_deg = 45.0;
    private_nh_.param("max_odom_orientation_jump_deg",
                      max_odom_orientation_jump_deg,
                      max_odom_orientation_jump_deg);
    max_odom_orientation_jump_rad_ =
        max_odom_orientation_jump_deg * kPi / 180.0;
    private_nh_.param("odom_discontinuity_window_s",
                      odom_discontinuity_window_s_, 0.5);
    private_nh_.param("publish_full_map", publish_full_map_, false);
    private_nh_.param("include_unknown_boundary_in_cost",
                      include_unknown_boundary_in_cost_, true);
    private_nh_.param("output_half_extent_x", output_half_extent_.x, 10.0);
    private_nh_.param("output_half_extent_y", output_half_extent_.y, 10.0);
    private_nh_.param("output_half_extent_z", output_half_extent_.z, 4.0);

    private_nh_.param("input_to_map_x", input_to_map_translation_.x, 0.0);
    private_nh_.param("input_to_map_y", input_to_map_translation_.y, 0.0);
    private_nh_.param("input_to_map_z", input_to_map_translation_.z, 0.0);
    double input_to_map_yaw_deg = 0.0;
    private_nh_.param("input_to_map_yaw_deg", input_to_map_yaw_deg, 0.0);
    input_to_map_yaw_rad_ = input_to_map_yaw_deg * kPi / 180.0;

    private_nh_.param("odom_to_sensor_x", odom_to_sensor_.x, 0.0);
    private_nh_.param("odom_to_sensor_y", odom_to_sensor_.y, 0.0);
    private_nh_.param("odom_to_sensor_z", odom_to_sensor_.z, 0.0);

    private_nh_.param("publish_virtual_floor", publish_virtual_floor_, true);
    private_nh_.param("virtual_floor_z", virtual_floor_z_, 0.0);
    private_nh_.param("publish_virtual_ceiling", publish_virtual_ceiling_,
                      true);
    private_nh_.param("virtual_ceiling_z", virtual_ceiling_z_, 4.0);

    private_nh_.param("occupied_topic", occupied_topic_,
                      std::string("/daib_map/local/occupied"));
    private_nh_.param("boundary_topic", boundary_topic_,
                      std::string("/daib_map/local/unknown_boundary"));
    private_nh_.param("free_topic", free_topic_,
                      std::string("/daib_map/local/known_free"));
    private_nh_.param("cost_topic", cost_topic_,
                      std::string("/daib_map/local/cost_cloud"));
    private_nh_.param("state_topic", state_topic_,
                      std::string("/daib_map/local/state"));
    private_nh_.param("stats_topic", stats_topic_,
                      std::string("/daib_map/local/stats"));

    map_update_rate_hz_ = std::max(0.1, map_update_rate_hz_);
    publish_rate_hz_ = std::max(0.1, publish_rate_hz_);
    sync_tolerance_s_ = std::max(0.0, sync_tolerance_s_);
    input_timeout_s_ = std::max(0.1, input_timeout_s_);
    max_odom_position_jump_m_ = std::max(0.0, max_odom_position_jump_m_);
    max_odom_orientation_jump_rad_ =
        std::max(0.0, max_odom_orientation_jump_rad_);
    odom_discontinuity_window_s_ =
        std::max(0.0, odom_discontinuity_window_s_);
  }

  Point3 transformToMap(const Point3 &point) const
  {
    const double cosine = std::cos(input_to_map_yaw_rad_);
    const double sine = std::sin(input_to_map_yaw_rad_);
    return {cosine * point.x - sine * point.y + input_to_map_translation_.x,
            sine * point.x + cosine * point.y + input_to_map_translation_.y,
            point.z + input_to_map_translation_.z};
  }

  void setState(const std::string &state, bool force = false)
  {
    if (!force && state == state_) return;
    state_ = state;
    std_msgs::String message;
    message.data = state;
    state_pub_.publish(message);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &message)
  {
    if (odom_discontinuity_latched_) return;
    if (message->header.frame_id != input_frame_ ||
        message->header.stamp.isZero())
    {
      setState("INVALID_CLOUD");
      ROS_ERROR_THROTTLE(1.0,
                         "Reject observation cloud frame '%s'; expected '%s'.",
                         message->header.frame_id.c_str(), input_frame_.c_str());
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
      const std::size_t input_count =
          static_cast<std::size_t>(message->width) * message->height;
      const std::size_t stride = std::max<std::size_t>(
          1, (input_count + max_rays_per_update_ - 1) /
                 max_rays_per_update_);
      pending.points.reserve(std::min(input_count, max_rays_per_update_));
      std::size_t index = 0;
      for (; x != x.end(); ++x, ++y, ++z, ++index)
      {
        if (index % stride != 0) continue;
        if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z))
          pending.points.push_back({*x, *y, *z});
      }
    }
    catch (const std::runtime_error &error)
    {
      setState("INVALID_CLOUD");
      ROS_ERROR_THROTTLE(1.0, "Malformed observation cloud: %s", error.what());
      return;
    }
    pending_cloud_.reset(new PendingCloud(std::move(pending)));
    processPendingCloud();
  }

  void originCallback(const geometry_msgs::PointStampedConstPtr &message)
  {
    if (odom_discontinuity_latched_) return;
    if (message->header.frame_id != input_frame_ ||
        message->header.stamp.isZero())
    {
      setState("INVALID_ORIGIN");
      return;
    }
    const Point3 point{message->point.x, message->point.y, message->point.z};
    if (!finite(point))
    {
      setState("INVALID_ORIGIN");
      return;
    }
    origins_.push_back({message->header.stamp, point});
    pruneOrigins(message->header.stamp);
    processPendingCloud();
  }

  void odomCallback(const nav_msgs::OdometryConstPtr &message)
  {
    if (odom_discontinuity_latched_) return;
    if (message->header.frame_id != input_frame_ ||
        (!expected_odom_child_frame_.empty() &&
         message->child_frame_id != expected_odom_child_frame_) ||
        message->header.stamp.isZero())
    {
      setState("INVALID_ODOM");
      return;
    }
    try
    {
      const Point3 pose_position{message->pose.pose.position.x,
                                 message->pose.pose.position.y,
                                 message->pose.pose.position.z};
      if (!finite(pose_position))
        throw std::runtime_error("non-finite odometry");
      if (latch_on_odom_discontinuity_ && have_last_odom_)
      {
        const double dt =
            (message->header.stamp - last_odom_stamp_).toSec();
        if (dt < 0.0)
        {
          latchOdomDiscontinuity("timestamp moved backward");
          return;
        }
        // FAST-LIVO timestamps publications with the current simulated clock,
        // so two updates can legitimately share one clock tick.
        if (dt == 0.0) return;
        if (dt <= odom_discontinuity_window_s_)
        {
          const double position_jump =
              distance(pose_position, last_odom_position_);
          const double orientation_jump = quaternionAngularDistance(
              message->pose.pose.orientation, last_odom_orientation_);
          if (position_jump > max_odom_position_jump_m_ ||
              orientation_jump > max_odom_orientation_jump_rad_)
          {
            latchOdomDiscontinuity("pose jump");
            return;
          }
        }
      }
      const Point3 offset =
          rotateByQuaternion(message->pose.pose.orientation, odom_to_sensor_);
      const Point3 point{message->pose.pose.position.x + offset.x,
                         message->pose.pose.position.y + offset.y,
                         message->pose.pose.position.z + offset.z};
      if (!finite(point)) throw std::runtime_error("non-finite odometry");
      last_odom_stamp_ = message->header.stamp;
      last_odom_position_ = pose_position;
      last_odom_orientation_ = message->pose.pose.orientation;
      have_last_odom_ = true;
      origins_.push_back({message->header.stamp, point});
      pruneOrigins(message->header.stamp);
      processPendingCloud();
    }
    catch (const std::runtime_error &error)
    {
      setState("INVALID_ODOM");
      ROS_ERROR_THROTTLE(1.0, "Reject map odometry: %s", error.what());
    }
  }

  void latchOdomDiscontinuity(const char *reason)
  {
    odom_discontinuity_latched_ = true;
    pending_cloud_.reset();
    origins_.clear();
    setState("SLAM_DISCONTINUITY", true);
    ROS_ERROR("Global-map fusion latched after SLAM discontinuity (%s). "
              "Restart after establishing a new camera_init-to-mission_map "
              "alignment.", reason);
  }

  void pruneOrigins(const ros::Time &latest)
  {
    while (origins_.size() > 2 &&
           (latest - origins_.front().stamp).toSec() > 2.0)
      origins_.pop_front();
  }

  bool nearestOrigin(const ros::Time &stamp, TimedOrigin *result) const
  {
    if (!result || origins_.empty()) return false;
    auto best = origins_.begin();
    double best_skew = std::fabs((best->stamp - stamp).toSec());
    for (auto current = origins_.begin(); current != origins_.end(); ++current)
    {
      const double skew = std::fabs((current->stamp - stamp).toSec());
      if (skew < best_skew)
      {
        best = current;
        best_skew = skew;
      }
    }
    if (best_skew > sync_tolerance_s_) return false;
    *result = *best;
    return true;
  }

  void processPendingCloud()
  {
    if (!pending_cloud_) return;
    TimedOrigin origin;
    if (!nearestOrigin(pending_cloud_->stamp, &origin))
    {
      setState("WAIT_ORIGIN");
      return;
    }
    if (!last_integrated_stamp_.isZero() &&
        (pending_cloud_->stamp - last_integrated_stamp_).toSec() <
            1.0 / map_update_rate_hz_)
    {
      pending_cloud_.reset();
      return;
    }

    std::vector<Point3> transformed;
    transformed.reserve(pending_cloud_->points.size());
    for (const Point3 &point : pending_cloud_->points)
      transformed.push_back(transformToMap(point));
    last_sensor_position_ = transformToMap(origin.point);
    map_->integrate(last_sensor_position_, transformed, max_rays_per_update_);
    last_integrated_stamp_ = pending_cloud_->stamp;
    last_success_wall_time_ = ros::WallTime::now();
    pending_cloud_.reset();
    setState("NORMAL");
  }

  void appendVirtualPlane(std::vector<Point3> *cost_points,
                          double z_value) const
  {
    if (!cost_points || cost_points->size() >= max_output_points_) return;
    const double minimum_x = std::max(
        map_config_.origin.x, last_sensor_position_.x - output_half_extent_.x);
    const double maximum_x = std::min(
        map_config_.origin.x + map_config_.size.x,
        last_sensor_position_.x + output_half_extent_.x);
    const double minimum_y = std::max(
        map_config_.origin.y, last_sensor_position_.y - output_half_extent_.y);
    const double maximum_y = std::min(
        map_config_.origin.y + map_config_.size.y,
        last_sensor_position_.y + output_half_extent_.y);
    for (double x = minimum_x + 0.5 * map_config_.resolution;
         x < maximum_x && cost_points->size() < max_output_points_;
         x += map_config_.resolution)
      for (double y = minimum_y + 0.5 * map_config_.resolution;
           y < maximum_y && cost_points->size() < max_output_points_;
           y += map_config_.resolution)
        cost_points->push_back({x, y, z_value});
  }

  void publishCallback(const ros::WallTimerEvent &)
  {
    if (last_integrated_stamp_.isZero()) return;
    Point3 center = last_sensor_position_;
    Point3 half_extent = output_half_extent_;
    if (publish_full_map_)
    {
      center = {map_config_.origin.x + map_config_.size.x * 0.5,
                map_config_.origin.y + map_config_.size.y * 0.5,
                map_config_.origin.z + map_config_.size.z * 0.5};
      half_extent = {map_config_.size.x * 0.5,
                     map_config_.size.y * 0.5,
                     map_config_.size.z * 0.5};
    }

    const bool need_cost = cost_pub_.getNumSubscribers() > 0;
    const bool need_occupied =
        need_cost || occupied_pub_.getNumSubscribers() > 0;
    const bool need_boundary =
        (need_cost && include_unknown_boundary_in_cost_) ||
        boundary_pub_.getNumSubscribers() > 0;
    const bool need_free = free_pub_.getNumSubscribers() > 0;
    const std::vector<Point3> occupied =
        need_occupied
            ? map_->occupiedPoints(center, half_extent, max_output_points_)
            : std::vector<Point3>();
    const std::vector<Point3> boundary =
        need_boundary
            ? map_->unknownBoundaryPoints(center, half_extent,
                                          max_output_points_)
            : std::vector<Point3>();
    const std::vector<Point3> free =
        need_free ? map_->freePoints(center, half_extent, max_free_points_)
                  : std::vector<Point3>();

    std::vector<Point3> cost;
    cost.reserve(std::min<std::size_t>(
        max_output_points_, occupied.size() + boundary.size() + 4096));
    // Hard geofence planes take priority over map visualization points when
    // the output cap is reached.
    if (need_cost && publish_virtual_floor_)
      appendVirtualPlane(&cost, virtual_floor_z_);
    if (need_cost && publish_virtual_ceiling_)
      appendVirtualPlane(&cost, virtual_ceiling_z_);
    if (need_cost)
    {
      for (const Point3 &point : occupied)
      {
        if (cost.size() >= max_output_points_) break;
        cost.push_back(point);
      }
      if (include_unknown_boundary_in_cost_)
        for (const Point3 &point : boundary)
        {
          if (cost.size() >= max_output_points_) break;
          cost.push_back(point);
        }
    }

    const ros::Time stamp = ros::Time::now();
    if (occupied_pub_.getNumSubscribers() > 0)
      occupied_pub_.publish(makeCloud(occupied, map_frame_, stamp));
    if (boundary_pub_.getNumSubscribers() > 0)
      boundary_pub_.publish(makeCloud(boundary, map_frame_, stamp));
    if (need_free)
      free_pub_.publish(makeCloud(free, map_frame_, stamp));
    if (need_cost)
      cost_pub_.publish(makeCloud(cost, map_frame_, stamp));

    const MapStats &stats = map_->stats();
    std_msgs::UInt64MultiArray stats_message;
    stats_message.data = {
        stats.epoch, stats.voxel_count, stats.free_count,
        stats.occupied_count, stats.integrated_rays, stats.rejected_rays,
        map_->memoryBytes(), occupied.size(), boundary.size(), cost.size()};
    stats_pub_.publish(stats_message);
  }

  void watchdogCallback(const ros::WallTimerEvent &)
  {
    if (odom_discontinuity_latched_) return;
    const ros::WallTime now = ros::WallTime::now();
    if (pending_cloud_ &&
        (now - pending_cloud_->received).toSec() > input_timeout_s_)
    {
      pending_cloud_.reset();
      setState("ORIGIN_TIMEOUT");
    }
    if (!last_success_wall_time_.isZero() &&
        (now - last_success_wall_time_).toSec() > input_timeout_s_)
      setState("STALE_INPUT");
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber origin_sub_;
  ros::Subscriber odom_sub_;
  ros::Publisher occupied_pub_;
  ros::Publisher boundary_pub_;
  ros::Publisher free_pub_;
  ros::Publisher cost_pub_;
  ros::Publisher state_pub_;
  ros::Publisher stats_pub_;
  ros::WallTimer publish_timer_;
  ros::WallTimer watchdog_timer_;

  std::unique_ptr<ObservationVoxelMap> map_;
  MapConfig map_config_;
  std::unique_ptr<PendingCloud> pending_cloud_;
  std::deque<TimedOrigin> origins_;
  Point3 last_sensor_position_;
  Point3 output_half_extent_{10.0, 10.0, 4.0};
  Point3 input_to_map_translation_;
  Point3 odom_to_sensor_;
  Point3 last_odom_position_;
  geometry_msgs::Quaternion last_odom_orientation_;
  ros::Time last_integrated_stamp_;
  ros::Time last_odom_stamp_;
  ros::WallTime last_success_wall_time_;

  std::string cloud_topic_;
  std::string origin_topic_;
  std::string odom_topic_;
  std::string input_frame_;
  std::string map_frame_;
  std::string expected_odom_child_frame_;
  std::string occupied_topic_;
  std::string boundary_topic_;
  std::string free_topic_;
  std::string cost_topic_;
  std::string state_topic_;
  std::string stats_topic_;
  std::string state_;
  bool use_origin_topic_ = true;
  bool publish_full_map_ = false;
  bool include_unknown_boundary_in_cost_ = true;
  bool publish_virtual_floor_ = true;
  bool publish_virtual_ceiling_ = true;
  bool latch_on_odom_discontinuity_ = false;
  bool odom_discontinuity_latched_ = false;
  bool have_last_odom_ = false;
  double virtual_floor_z_ = 0.0;
  double virtual_ceiling_z_ = 4.0;
  double input_to_map_yaw_rad_ = 0.0;
  double map_update_rate_hz_ = 10.0;
  double publish_rate_hz_ = 10.0;
  double sync_tolerance_s_ = 0.02;
  double input_timeout_s_ = 0.5;
  double max_odom_position_jump_m_ = 2.0;
  double max_odom_orientation_jump_rad_ = kPi / 4.0;
  double odom_discontinuity_window_s_ = 0.5;
  std::size_t max_rays_per_update_ = 1024;
  std::size_t max_output_points_ = 60000;
  std::size_t max_free_points_ = 20000;
};

}  // namespace daib_global_map

int main(int argc, char **argv)
{
  ros::init(argc, argv, "observation_map");
  try
  {
    daib_global_map::ObservationMapNode node;
    ros::spin();
  }
  catch (const std::exception &error)
  {
    std::cerr << "Failed to start observation map: " << error.what()
              << std::endl;
    ROS_FATAL("Failed to start observation map: %s", error.what());
    return 1;
  }
  return 0;
}
