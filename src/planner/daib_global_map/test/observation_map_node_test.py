#!/usr/bin/env python3

import threading
import time
import unittest

import rospy
import rostest
import sensor_msgs.point_cloud2 as point_cloud2
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String


class ObservationMapNodeContract(unittest.TestCase):

    def setUp(self):
        self._condition = threading.Condition()
        self._state = None
        self._state_sub = rospy.Subscriber(
            "/test/global_state", String, self._state_callback, queue_size=10)
        self._cloud_pub = rospy.Publisher(
            "/test/global_cloud", PointCloud2, queue_size=1)
        self._odom_pub = rospy.Publisher(
            "/test/global_odom", Odometry, queue_size=10)
        self._wait_for(lambda: self._cloud_pub.get_num_connections() > 0 and
                       self._odom_pub.get_num_connections() > 0)

    def _state_callback(self, message):
        with self._condition:
            self._state = message.data
            self._condition.notify_all()

    def _wait_for(self, predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        with self._condition:
            while not predicate():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    self.fail("timed out; last state={!r}".format(self._state))
                self._condition.wait(min(0.05, remaining))

    @staticmethod
    def _odom(stamp, x):
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "camera_init"
        message.child_frame_id = "aft_mapped"
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.0
        return message

    @staticmethod
    def _cloud(stamp):
        header = Header(stamp=stamp, frame_id="camera_init")
        return point_cloud2.create_cloud_xyz32(header, [(2.0, 0.0, 1.0)])

    def test_pose_jump_latches_global_fusion(self):
        stamp = rospy.Time.now()
        self._odom_pub.publish(self._odom(stamp, 0.0))
        self._cloud_pub.publish(self._cloud(stamp))
        self._wait_for(lambda: self._state == "NORMAL")

        self._odom_pub.publish(self._odom(stamp, 0.0))
        rospy.sleep(0.1)
        self.assertEqual("NORMAL", self._state)

        jump_stamp = stamp + rospy.Duration.from_sec(0.1)
        self._odom_pub.publish(self._odom(jump_stamp, 2.0))
        self._wait_for(lambda: self._state == "SLAM_DISCONTINUITY")

        later_stamp = stamp + rospy.Duration.from_sec(0.2)
        self._odom_pub.publish(self._odom(later_stamp, 0.1))
        self._cloud_pub.publish(self._cloud(later_stamp))
        rospy.sleep(0.2)
        self.assertEqual("SLAM_DISCONTINUITY", self._state)


if __name__ == "__main__":
    rospy.init_node("observation_map_node_contract_test")
    rostest.rosrun("daib_global_map", "observation_map_node_contract",
                   ObservationMapNodeContract)
