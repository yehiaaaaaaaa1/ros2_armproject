# ROS 2 Robotic Arm: URDF, Simulation & Arduino Hardware Control

ROS 2 Humble project modeling a 4-DOF robotic arm (Base 8 cm, L1 12 cm, L2 15 cm, L3 9 cm, End Effector 6 cm), simulated in Gazebo and RViz2, and bridged to two physical servos via an Arduino Uno.

## Dependencies

- ROS 2 Humble
- `ros-humble-ros-gz`
- `ros-humble-gz-ros2-control`
- `ros-humble-ros2-control`
- `ros-humble-ros2-controllers`
- `ros-humble-rqt-joint-trajectory-controller`
- `ros-humble-xacro`
- `python3-serial`
- Arduino IDE (`Servo` library)

## Transport & Message Format

- **Transport:** USB Serial (`115200` baud) via `pyserial`.
- **Message Format:** Plain-text CSV ending with newline: `<joint1_deg>,<joint2_deg>\n` (e.g., `90,120\n`).
- **Angle Conversion:** Joint angles in radians (`[-1.5708, +1.5708]`) are converted to degrees, shifted by `+90°`, and clamped to `0-180°`.

## Pin Mapping (Arduino Uno)

| Board Pin | Connects To | ROS 2 Joint |
|---|---|---|
| D9 (PWM) | Servo 1 signal (left / right pan) | `joint1` |
| D10 (PWM) | Servo 2 signal (up / down tilt) | `joint2` |
| GND | External 5V supply GND + Servo GNDs | Common ground |

## Build & Run

Build the workspace:

    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    source install/setup.bash

1. Launch Gazebo, RViz2, and controllers:

        ros2 launch arm_project sim_and_rviz.launch.py

   In RViz2, set **Fixed Frame** to `base_link` and add a **RobotModel** display subscribed to `/robot_description`.

2. Test automated Python trajectory publisher (optional):

        ros2 run arm_project trajectory_publisher

3. Upload `arduino/servo_bridge.ino` to the Arduino Uno and start the hardware bridge:

        ros2 run arm_project arduino_bridge --ros-args -p port:=/dev/ttyACM0

4. Control Gazebo, RViz2, and physical servos together via GUI sliders:

        ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
