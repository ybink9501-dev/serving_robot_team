"""Relay Gazebo ground-truth poses to a ROS evidence-only topic."""
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboTransportNode
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class TruthRelay(Node):
    """Publish selected Gazebo poses as evidence; never feed control or TF."""

    def __init__(self):
        super().__init__('gazebo_truth_evidence')
        self.publisher = self.create_publisher(TFMessage, '/cafe/gazebo_pose_truth', 10)
        self.gz_node = GazeboTransportNode()
        self.topic = '/world/cafe/dynamic_pose/info'
        if not self.gz_node.subscribe(Pose_V, self.topic, self.on_pose):
            raise RuntimeError(f'Unable to subscribe to Gazebo topic {self.topic}')
        self.get_logger().info(f'Relaying evidence poses from {self.topic}')

    def on_pose(self, message):
        output = TFMessage()
        stamp = message.header.stamp
        for pose in message.pose:
            name = pose.name
            if not (
                name in ('robot_01', 'robot_02')
                or name.startswith('test_person')
                or name.startswith('dynamic_')
                or name.startswith('moving_obstacle')
            ):
                continue
            value = TransformStamped()
            value.header.frame_id = 'world'
            value.header.stamp.sec = stamp.sec
            value.header.stamp.nanosec = stamp.nsec
            value.child_frame_id = name
            value.transform.translation.x = pose.position.x
            value.transform.translation.y = pose.position.y
            value.transform.translation.z = pose.position.z
            value.transform.rotation.x = pose.orientation.x
            value.transform.rotation.y = pose.orientation.y
            value.transform.rotation.z = pose.orientation.z
            value.transform.rotation.w = pose.orientation.w
            output.transforms.append(value)
        if output.transforms:
            self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TruthRelay()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
