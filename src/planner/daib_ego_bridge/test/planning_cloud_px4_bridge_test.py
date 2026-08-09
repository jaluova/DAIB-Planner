#!/usr/bin/env python3

import math
import threading
import time
import unittest

import rospy
import rostest
import sensor_msgs.point_cloud2 as point_cloud2
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String


class PlanningCloudPx4BridgeContract(unittest.TestCase):
    def setUp(self):
        self._condition = threading.Condition()
        self._state = None
        self._valid = None
        self._output_cloud = None
        self._output_origin = None
        self._state_sub = rospy.Subscriber(
            "/test/planning_input_state", String, self._state_callback,
            queue_size=20)
        self._valid_sub = rospy.Subscriber(
            "/test/planning_input_valid", Bool, self._valid_callback,
            queue_size=20)
        self._cloud_sub = rospy.Subscriber(
            "/test/planning_cloud", PointCloud2, self._cloud_callback,
            queue_size=10)
        self._origin_sub = rospy.Subscriber(
            "/test/planning_origin", PointStamped, self._origin_callback,
            queue_size=10)
        self._odom_pub = rospy.Publisher(
            "/test/odom", Odometry, queue_size=20)
        self._input_cloud_pub = rospy.Publisher(
            "/test/planning_cloud_lidar", PointCloud2, queue_size=10)
        self._wait_for(lambda: self._input_cloud_pub.get_num_connections() > 0)
        self._wait_for(lambda: self._odom_pub.get_num_connections() > 0)
        self._wait_for(lambda: self._state is not None)

    def _state_callback(self, message):
        with self._condition:
            self._state = message.data
            self._condition.notify_all()

    def _valid_callback(self, message):
        with self._condition:
            self._valid = message.data
            self._condition.notify_all()

    def _cloud_callback(self, message):
        with self._condition:
            self._output_cloud = message
            self._condition.notify_all()

    def _origin_callback(self, message):
        with self._condition:
            self._output_origin = message
            self._condition.notify_all()

    def _wait_for(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        with self._condition:
            while not predicate():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    self.fail("Timed out; state={!r}".format(self._state))
                self._condition.wait(min(0.05, remaining))

    @staticmethod
    def _cloud(stamp, frame, points):
        header = Header(stamp=rospy.Time.from_sec(stamp), frame_id=frame)
        return point_cloud2.create_cloud_xyz32(header, points)

    @staticmethod
    def _odom(stamp, x, frame="map", child="base_link"):
        message = Odometry()
        message.header.stamp = rospy.Time.from_sec(stamp)
        message.header.frame_id = frame
        message.child_frame_id = child
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.0
        return message

    def _publish_cloud_and_expect(self, message, state):
        self._input_cloud_pub.publish(message)
        self._wait_for(lambda: self._state == state)
        self.assertFalse(self._valid)

    def test_validation_interpolation_transform_jump_and_stale(self):
        self.assertEqual("WAIT_ODOM", self._state)
        self._publish_cloud_and_expect(
            self._cloud(1.0, "wrong_lidar", [(0.0, 0.0, 0.0)]),
            "INVALID_FRAME")
        self._publish_cloud_and_expect(
            self._cloud(0.0, "laser_livox", [(0.0, 0.0, 0.0)]),
            "INVALID_STAMP")
        self._publish_cloud_and_expect(
            self._cloud(2.0, "laser_livox", []), "EMPTY_CLOUD")
        self._publish_cloud_and_expect(
            self._cloud(3.0, "laser_livox",
                        [(math.nan, math.nan, math.nan)]),
            "EMPTY_CLOUD")

        self._odom_pub.publish(self._odom(9.0, 0.0, frame="wrong_map"))
        self._wait_for(lambda: self._state == "INVALID_FRAME")
        self._odom_pub.publish(self._odom(10.0, 0.0))
        self._wait_for(lambda: self._state == "WAIT_CLOUD")
        self._odom_pub.publish(self._odom(10.1, 0.1))

        self._input_cloud_pub.publish(
            self._cloud(10.05, "laser_livox",
                        [(1.0, 0.0, 0.0), (math.nan, 0.0, 0.0)]))
        self._wait_for(
            lambda: self._state == "NORMAL" and
            self._output_cloud is not None and self._output_origin is not None)
        self.assertTrue(self._valid)
        self.assertEqual("map", self._output_cloud.header.frame_id)
        self.assertEqual(
            rospy.Time.from_sec(10.05), self._output_cloud.header.stamp)
        points = list(point_cloud2.read_points(
            self._output_cloud, field_names=("x", "y", "z"),
            skip_nans=False))
        self.assertEqual(1, len(points))
        self.assertAlmostEqual(1.10, points[0][0], places=5)
        self.assertAlmostEqual(0.0, points[0][1], places=5)
        self.assertAlmostEqual(0.095, points[0][2], places=5)
        self.assertEqual("map", self._output_origin.header.frame_id)
        self.assertEqual(
            rospy.Time.from_sec(10.05), self._output_origin.header.stamp)
        self.assertAlmostEqual(0.10, self._output_origin.point.x, places=5)
        self.assertAlmostEqual(0.0, self._output_origin.point.y, places=5)
        self.assertAlmostEqual(0.095, self._output_origin.point.z, places=5)

        self._publish_cloud_and_expect(
            self._cloud(10.05, "laser_livox", [(1.0, 0.0, 0.0)]),
            "INVALID_STAMP")
        self._odom_pub.publish(self._odom(10.2, 1.0))
        self._wait_for(lambda: self._state == "ODOM_JUMP")
        self._odom_pub.publish(self._odom(10.4, 1.0))
        self._publish_cloud_and_expect(
            self._cloud(10.3, "laser_livox", [(0.0, 0.0, 0.0)]),
            "ODOM_GAP")
        self._wait_for(lambda: self._state == "STALE_INPUT", timeout=2.0)
        self.assertFalse(self._valid)


if __name__ == "__main__":
    rospy.init_node("planning_cloud_px4_bridge_contract_test")
    rostest.rosrun(
        "daib_ego_bridge", "planning_cloud_px4_bridge_contract",
        PlanningCloudPx4BridgeContract)
