import math
import time
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace


# Lab 3 link dimensions (meters)
BASE_H = 0.071
L1 = 0.10
L2 = 0.128
L3 = 0.07
L_EE = 0.11

D1 = BASE_H + L1        # Vertical height from working plane to shoulder (joint2)
L_UPPER = L2            # Shoulder to elbow
L_LOWER = L3 + L_EE     # Elbow to end-effector tip (when joint4 = 0)

GRIPPER_OPEN = 0.0
GRIPPER_CLOSED = 0.028


def mat_mul(A, B):
    return [
        [sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def trans_z(d):
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


def rot_z(theta):
    c, s = math.cos(theta), math.sin(theta)
    return [
        [c, -s, 0.0, 0.0],
        [s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def rot_y(theta):
    c, s = math.cos(theta), math.sin(theta)
    return [
        [ c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def forward_kinematics(q1, q2, q3, q4):
    """Compute end-effector (x, y, z) in base_link frame via 4x4 transforms."""
    T01 = mat_mul(trans_z(BASE_H), rot_z(q1))
    T12 = mat_mul(trans_z(L1), rot_y(q2))
    T23 = mat_mul(trans_z(L2), rot_y(q3))
    T34 = mat_mul(trans_z(L3), rot_y(q4))
    T4E = trans_z(L_EE)

    T = mat_mul(mat_mul(mat_mul(mat_mul(T01, T12), T23), T34), T4E)
    return (T[0][3], T[1][3], T[2][3])


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def inverse_kinematics(x, y, z):
    """Analytical geometric IK for target (x, y, z). Returns (q1, q2, q3, q4) or None."""
    r = math.hypot(x, y)
    s = z - D1
    dist = math.hypot(r, s)

    # Workspace reachability check
    if dist > (L_UPPER + L_LOWER) or dist < abs(L_UPPER - L_LOWER):
        return None

    q1 = math.atan2(y, x) if r > 1e-6 else 0.0
    r_signed = r

    # Keep base rotation inside physical servo range [-pi/2, +pi/2]
    if q1 > math.pi / 2.0:
        q1 -= math.pi
        r_signed = -r
    elif q1 < -math.pi / 2.0:
        q1 += math.pi
        r_signed = -r

    cos_q3 = (dist * dist - L_UPPER * L_UPPER - L_LOWER * L_LOWER) / (2.0 * L_UPPER * L_LOWER)
    if cos_q3 < -1.0 or cos_q3 > 1.0:
        return None

    q3_mag = math.acos(max(-1.0, min(1.0, cos_q3)))
    alpha = math.atan2(r_signed, s)

    # Try elbow-up first, then elbow-down
    for q3 in (q3_mag, -q3_mag):
        beta = math.atan2(L_LOWER * math.sin(q3), L_UPPER + L_LOWER * math.cos(q3))
        q2 = wrap_pi(alpha - beta)
        if -1.5708 <= q2 <= 1.5708 and -2.8 <= q3 <= 2.8:
            return (q1, q2, q3, 0.0)

    return None


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.cb_group = ReentrantCallbackGroup()

        self.joint_lock = threading.Lock()
        self.current_joints = {
            'joint1': 0.0,
            'joint2': 0.0,
            'joint3': 0.0,
            'joint4': 0.0,
            'gripper_joint': GRIPPER_OPEN,
        }

        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )

        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.cb_group,
        )

        self._action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )
        self.get_logger().info('PickAndPlace Action Server ready on /pick_and_place')

    def joint_state_callback(self, msg: JointState):
        with self.joint_lock:
            for name, pos in zip(msg.name, msg.position):
                if name in self.current_joints:
                    self.current_joints[name] = pos

    def get_ee_position(self):
        with self.joint_lock:
            q1 = self.current_joints['joint1']
            q2 = self.current_joints['joint2']
            q3 = self.current_joints['joint3']
            q4 = self.current_joints['joint4']
        return forward_kinematics(q1, q2, q3, q4)

    def send_command(self, q1, q2, q3, q4, gripper, duration_sec=2):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [float(q1), float(q2), float(q3), float(q4), float(gripper)]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        msg.points.append(pt)
        self.traj_pub.publish(msg)

    def goal_callback(self, goal_request):
        self.get_logger().info('Received PickAndPlace goal request')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received cancel request')
        return CancelResponse.ACCEPT

    def wait_for_arrival(self, goal_handle, target_xyz, status_code, tol_m=0.015, timeout_s=8.0):
        tx, ty, tz = target_xyz
        feedback = PickAndPlace.Feedback()
        feedback.status = status_code

        start_time = time.monotonic()
        while (time.monotonic() - start_time) < timeout_s:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return False

            cx, cy, cz = self.get_ee_position()
            dist_m = math.sqrt((tx - cx) ** 2 + (ty - cy) ** 2 + (tz - cz) ** 2)
            feedback.distance = int(round(dist_m * 1000.0))
            goal_handle.publish_feedback(feedback)

            if dist_m <= tol_m:
                return True

            time.sleep(0.1)

        self.get_logger().warn(f'Timeout waiting for status {status_code} (last dist={feedback.distance} mm)')
        return True

    def execute_callback(self, goal_handle):
        result = PickAndPlace.Result()
        pick = goal_handle.request.pick_pose.position
        drop = goal_handle.request.drop_pose.position

        # Solve IK for both poses up front so unreachable goals abort cleanly
        pick_q = inverse_kinematics(pick.x, pick.y, pick.z)
        drop_q = inverse_kinematics(drop.x, drop.y, drop.z)

        if pick_q is None:
            self.get_logger().error(f'Unreachable pick_pose: ({pick.x:.3f}, {pick.y:.3f}, {pick.z:.3f})')
            goal_handle.abort()
            result.success = False
            return result

        if drop_q is None:
            self.get_logger().error(f'Unreachable drop_pose: ({drop.x:.3f}, {drop.y:.3f}, {drop.z:.3f})')
            goal_handle.abort()
            result.success = False
            return result

        # --- STATUS 0: Moving to object (pick_pose) ---
        self.get_logger().info(f'Status 0: Moving to pick_pose -> joints={[round(a, 2) for a in pick_q]}')
        self.send_command(*pick_q, GRIPPER_OPEN, duration_sec=2)
        if not self.wait_for_arrival(goal_handle, (pick.x, pick.y, pick.z), status_code=0):
            result.success = False
            return result

        # --- STATUS 1: Gripping the object ---
        self.get_logger().info('Status 1: Gripping the object')
        self.send_command(*pick_q, GRIPPER_CLOSED, duration_sec=1)
        fb = PickAndPlace.Feedback(status=1, distance=0)
        for _ in range(15):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                return result
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)

        # --- STATUS 2: Moving the object (drop_pose) ---
        self.get_logger().info(f'Status 2: Moving to drop_pose -> joints={[round(a, 2) for a in drop_q]}')
        self.send_command(*drop_q, GRIPPER_CLOSED, duration_sec=2)
        if not self.wait_for_arrival(goal_handle, (drop.x, drop.y, drop.z), status_code=2):
            result.success = False
            return result

        # --- STATUS 3: Dropping the object ---
        self.get_logger().info('Status 3: Dropping the object')
        self.send_command(*drop_q, GRIPPER_OPEN, duration_sec=1)
        fb = PickAndPlace.Feedback(status=3, distance=0)
        for _ in range(15):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                return result
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)

        goal_handle.succeed()
        result.success = True
        self.get_logger().info('Pick-and-Place sequence completed successfully!')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
