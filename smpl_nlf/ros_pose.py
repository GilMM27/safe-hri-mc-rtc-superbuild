"""ROS 2 publisher for the live articulated human pose stream."""

from array import array

import rclpy
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8MultiArray


class PosePublisher:
    def __init__(self, topic):
        self.context = Context()
        rclpy.init(context=self.context)
        try:
            self.node = rclpy.create_node('nlf_human_fitter', context=self.context)
            self.publisher = self.node.create_publisher(
                UInt8MultiArray, topic,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE),
            )
        except Exception:
            self.context.try_shutdown()
            raise

    def publish(self, packet):
        self.publisher.publish(UInt8MultiArray(data=array('B', packet)))

    def close(self):
        self.node.destroy_node()
        self.context.try_shutdown()
