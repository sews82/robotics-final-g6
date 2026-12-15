#!/usr/bin/env python3
"""R4 모드 분리: 경로점 모드와 원격조작 모드 중 한 쪽 명령만 /so101/joint_command로 넘긴다.

  구독  /so101/waypoint_cmd   sensor_msgs/JointState  (R3 so101_pick_place, -p cmd_topic:=/so101/waypoint_cmd)
  구독  /so101/teleop_cmd     sensor_msgs/JointState  (so101_teleop_replay)
  발행  /so101/joint_command  sensor_msgs/JointState  → Isaac Sim
  발행  /so101/mode           std_msgs/String  (1 Hz, 현재 모드)
  서비스 /so101_mode/waypoint, /so101_mode/teleop   std_srvs/Trigger  (모드 전환)

선택되지 않은 쪽 메시지는 버린다. 모드를 바꾸면 새 모드의 첫 명령이 올 때까지 아무것도 보내지 않으므로
Isaac Sim 관절 드라이브는 마지막 목표값을 유지한다.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

MODES = ("waypoint", "teleop")


class ModeMux(Node):
    def __init__(self):
        super().__init__("so101_mode_mux")
        self.declare_parameter("mode", "teleop")
        mode = self.get_parameter("mode").value
        if mode not in MODES:
            raise SystemExit(f"mode는 {MODES} 중 하나: {mode}")
        self.mode = mode
        self.counts = {m: 0 for m in MODES}
        self.dropped = {m: 0 for m in MODES}
        self.out = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.mode_pub = self.create_publisher(String, "/so101/mode", 10)
        for m in MODES:
            self.create_subscription(JointState, f"/so101/{m}_cmd", lambda msg, m=m: self.on_cmd(m, msg), 10)
            self.create_service(Trigger, f"/so101_mode/{m}", lambda req, res, m=m: self.on_switch(m, res))
        self.create_timer(1.0, self.publish_mode)
        self.get_logger().info(f"시작 모드: {self.mode}")

    def on_cmd(self, source, msg):
        if source == self.mode:
            self.out.publish(msg)
            self.counts[source] += 1
        else:
            self.dropped[source] += 1

    def on_switch(self, mode, res):
        old, self.mode = self.mode, mode
        self.get_logger().info(f"모드 전환 {old} → {mode} (지금까지 버린 명령 {self.dropped})")
        self.publish_mode()
        res.success, res.message = True, f"{old} -> {mode}"
        return res

    def publish_mode(self):
        self.mode_pub.publish(String(data=self.mode))


def main():
    rclpy.init()
    node = ModeMux()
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
