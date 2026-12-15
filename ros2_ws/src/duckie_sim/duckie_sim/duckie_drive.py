#!/usr/bin/env python3
"""Duckiebot 바퀴 제어 노드 (Isaac Sim 5.1 + ROS 2 Humble, Isaac Sim 6.2 + ROS 2 Jazzy에서 동작 확인)

기말 프로젝트 R1의 모터 제어 두 층을 한 노드에 담았다.

  고수준:  /duckie/cmd_vel  (geometry_msgs/Twist, v [m/s], omega [rad/s])
              |  차동구동 변환식
              v
  저수준:  /duckie/wheel_left_cmd, /duckie/wheel_right_cmd  (std_msgs/Float64, 바퀴 각속도 [rad/s])
              |
              v
  Isaac Sim: /joint_command  (sensor_msgs/JointState, 관절 이름 + velocity)

변환식 (안내문 R1, Duckietown kinematics_node와 같은 식)
  omega_L = (v - L*omega/2) / r
  omega_R = (v + L*omega/2) / r

실행:
  ros2 run duckie_sim duckie_drive          (colcon build 후)
  python3 duckie_drive.py                  (파일 직접 실행)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState

# Duckietown 공식 kinematics 기본값 (duckietown/dt-core, kinematics_node/default.yaml)
WHEEL_RADIUS = 0.0318  # r [m]
BASELINE = 0.1         # L, 두 바퀴 사이 거리 [m]

# Isaac Sim Stage의 관절 이름과 정확히 같아야 한다
LEFT_JOINT = "wheel_joint_left"
RIGHT_JOINT = "wheel_joint_right"


def twist_to_wheels(v, omega, r=WHEEL_RADIUS, baseline=BASELINE):
    """선속도 v [m/s], 각속도 omega [rad/s] -> (왼쪽, 오른쪽) 바퀴 각속도 [rad/s]"""
    omega_l = (v - 0.5 * omega * baseline) / r
    omega_r = (v + 0.5 * omega * baseline) / r
    return omega_l, omega_r


class DuckieDrive(Node):
    def __init__(self):
        super().__init__("duckie_drive")

        # 마지막 명령 뒤 이 시간(초) 동안 새 명령이 없으면 바퀴를 멈춘다 (안전장치)
        self.declare_parameter("timeout", 0.5)
        # Isaac Sim으로 보내는 주기 [Hz]
        self.declare_parameter("rate", 20.0)
        self.timeout = self.get_parameter("timeout").value
        rate = self.get_parameter("rate").value

        # 저수준 목표값과 마지막으로 받은 시각
        self.target = {"left": 0.0, "right": 0.0}
        self.last_time = {"left": None, "right": None}

        # 고수준 -> 저수준
        self.pub_left = self.create_publisher(Float64, "/duckie/wheel_left_cmd", 10)
        self.pub_right = self.create_publisher(Float64, "/duckie/wheel_right_cmd", 10)
        self.create_subscription(Twist, "/duckie/cmd_vel", self.on_cmd_vel, 10)

        # 저수준 -> Isaac Sim
        self.create_subscription(Float64, "/duckie/wheel_left_cmd", self.on_left, 10)
        self.create_subscription(Float64, "/duckie/wheel_right_cmd", self.on_right, 10)
        self.pub_joint = self.create_publisher(JointState, "/joint_command", 10)
        self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            f"duckie_drive 시작: r={WHEEL_RADIUS} m, L={BASELINE} m, timeout={self.timeout} s"
        )

    # 고수준: cmd_vel -> 좌우 바퀴 명령
    def on_cmd_vel(self, msg):
        omega_l, omega_r = twist_to_wheels(msg.linear.x, msg.angular.z)
        self.pub_left.publish(Float64(data=omega_l))
        self.pub_right.publish(Float64(data=omega_r))

    # 저수준: 바퀴 명령 저장
    def on_left(self, msg):
        self.target["left"] = msg.data
        self.last_time["left"] = self.get_clock().now()

    def on_right(self, msg):
        self.target["right"] = msg.data
        self.last_time["right"] = self.get_clock().now()

    def _current(self, side):
        """시간 초과된 바퀴는 0으로 본다"""
        t = self.last_time[side]
        if t is None:
            return 0.0
        age = (self.get_clock().now() - t).nanoseconds * 1e-9
        return self.target[side] if age <= self.timeout else 0.0

    # 주기적으로 Isaac Sim에 관절 속도 명령 전송
    def on_timer(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [LEFT_JOINT, RIGHT_JOINT]
        msg.velocity = [self._current("left"), self._current("right")]
        self.pub_joint.publish(msg)


def main():
    rclpy.init()
    node = DuckieDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
