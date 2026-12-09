import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class ArmTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('arm_trajectory_publisher')
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.poses = [
            [0.0, 0.0, 0.0, 0.0],
            [0.8, 0.5, -0.4, 0.3],
            [-0.8, -0.5, 0.4, -0.3],
        ]
        self.idx = 0
        self.timer = self.create_timer(3.0, self.send_next_pose)

    def send_next_pose(self):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        point = JointTrajectoryPoint()
        point.positions = self.poses[self.idx]
        point.time_from_start = Duration(sec=2, nanosec=0)
        msg.points.append(point)

        self.pub.publish(msg)
        self.get_logger().info(f'Published pose {self.idx}: {point.positions}')
        self.idx = (self.idx + 1) % len(self.poses)


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
