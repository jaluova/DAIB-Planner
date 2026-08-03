#!/usr/bin/env python3
"""Expose aligned PX4 local odometry in the FAST-LIVO camera_init frame."""

import copy
import math

import rospy
from nav_msgs.msg import Odometry


class Px4OdomCameraInit:
    def __init__(self):
        self.px4_topic = rospy.get_param(
            "~px4_odom_topic", "/iris_0/mavros/local_position/odom"
        )
        self.slam_topic = rospy.get_param(
            "~slam_odom_topic", "/daib_slam/imu_odom"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/daib_px4/odom_camera_init"
        )
        self.output_frame = rospy.get_param("~output_frame", "camera_init")
        self.max_initial_error = float(
            rospy.get_param("~max_initial_position_error_m", 0.5)
        )
        self.required_samples = max(
            1, int(rospy.get_param("~required_alignment_samples", 10))
        )

        self.latest_slam = None
        self.good_samples = 0
        self.aligned = False
        self.publisher = rospy.Publisher(
            self.output_topic, Odometry, queue_size=10
        )
        rospy.Subscriber(
            self.slam_topic,
            Odometry,
            self.slam_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        rospy.Subscriber(
            self.px4_topic,
            Odometry,
            self.px4_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        rospy.logwarn(
            "PX4 odom adapter is a frame relabel for an aligned simulation "
            "start; it does not estimate map -> camera_init. Waiting for %d "
            "samples within %.2f m.",
            self.required_samples,
            self.max_initial_error,
        )

    @staticmethod
    def finite_position(message):
        position = message.pose.pose.position
        return all(math.isfinite(value) for value in (position.x, position.y, position.z))

    def slam_callback(self, message):
        if self.finite_position(message):
            self.latest_slam = message

    def px4_callback(self, message):
        if not self.finite_position(message):
            return

        if not self.aligned:
            if self.latest_slam is None:
                rospy.logwarn_throttle(2.0, "Waiting for FAST-LIVO odometry before alignment.")
                return

            px4 = message.pose.pose.position
            slam = self.latest_slam.pose.pose.position
            error = math.sqrt(
                (px4.x - slam.x) ** 2
                + (px4.y - slam.y) ** 2
                + (px4.z - slam.z) ** 2
            )
            if error > self.max_initial_error:
                self.good_samples = 0
                rospy.logerr_throttle(
                    1.0,
                    "PX4/SLAM origins are not aligned: position error %.3f m "
                    "> %.3f m. Keep EGO stopped and restart SLAM at the "
                    "vehicle start pose.",
                    error,
                    self.max_initial_error,
                )
                return

            self.good_samples += 1
            if self.good_samples < self.required_samples:
                return
            self.aligned = True
            rospy.logwarn(
                "PX4/SLAM start alignment accepted at %.3f m. Publishing %s.",
                error,
                self.output_topic,
            )

        output = copy.deepcopy(message)
        output.header.frame_id = self.output_frame
        self.publisher.publish(output)


def main():
    rospy.init_node("px4_odom_camera_init")
    Px4OdomCameraInit()
    rospy.spin()


if __name__ == "__main__":
    main()
