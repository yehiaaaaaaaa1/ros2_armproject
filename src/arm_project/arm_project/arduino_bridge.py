import math
import time
import serial
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


class ArduinoServoBridge(Node):
    def __init__(self):
        super().__init__('arduino_servo_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        self.ser = serial.Serial(port, baud, timeout=1)
        time.sleep(2.0)

        self.last_deg = {'joint1': 90, 'joint2': 90}
        self.sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )
        self.get_logger().info(f'Connected to Arduino on {port} at {baud} baud')

    @staticmethod
    def rad_to_servo_deg(rad: float) -> int:
        deg = int(round(math.degrees(rad) + 90.0))
        return max(0, min(180, deg))

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return

        new_deg = self.last_deg.copy()
        for name, pos in zip(msg.joint_names, msg.points[-1].positions):
            if name in new_deg:
                new_deg[name] = self.rad_to_servo_deg(pos)

        if new_deg != self.last_deg:
            self.last_deg = new_deg
            cmd = f"{self.last_deg['joint1']},{self.last_deg['joint2']}\n"
            self.ser.write(cmd.encode('ascii'))
            self.get_logger().info(f'Sent to Arduino: {cmd.strip()}')


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoServoBridge()
    try:
        rclpy.spin(node)
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()
