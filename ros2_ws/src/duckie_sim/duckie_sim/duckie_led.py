#!/usr/bin/env python3
"""Duckiebot LED 서비스 노드 (Isaac Sim 5.1 + ROS 2 Humble, Isaac Sim 6.2 + ROS 2 Jazzy에서 동작 확인)

기말 프로젝트 R1의 LED 서비스(red, green, blue).

  사람 / mission manager
      |  ros2 service call /duckie_led_control/green std_srvs/srv/Trigger
      v
  duckie_led (이 노드)
      |  /set_prim_attribute (isaac_ros2_messages/srv/SetPrimAttribute)
      |  path = /World/duckiebot/body/led, attribute = primvars:displayColor
      v
  Isaac Sim의 ROS2 Service Prim 노드 -> LED 구의 색이 바뀜

제공 서비스 (std_srvs/srv/Trigger):
  /duckie_led_control/red, /duckie_led_control/green, /duckie_led_control/blue, /duckie_led_control/off
현재 색 알림 토픽:
  /duckie/led_state (std_msgs/String)

실행 (Isaac Sim이 Play 중이어야 함, isaac_ros2_messages 빌드·source 필요):
  ros2 run duckie_sim duckie_led           (colcon build 후)
  python3 duckie_led.py                    (파일 직접 실행)
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from std_msgs.msg import String
from isaac_ros2_messages.srv import SetPrimAttribute

LED_PRIM = "/World/duckiebot/body/led"
COLOR_ATTR = "primvars:displayColor"

# 색 이름 -> displayColor 값 (RGB, 0~1). displayColor는 색 배열이라 [[r, g, b]] 꼴로 보낸다
COLORS = {
    "red": [1.0, 0.0, 0.0],
    "green": [0.0, 1.0, 0.0],
    "blue": [0.0, 0.0, 1.0],
    "off": [0.1, 0.1, 0.1],
}


def color_to_json(rgb):
    """[r, g, b] -> '[[r, g, b]]' (SetPrimAttribute의 value는 JSON 문자열)"""
    return "[[" + ", ".join(f"{c:.1f}" for c in rgb) + "]]"


class DuckieLed(Node):
    def __init__(self):
        super().__init__("duckie_led")
        self.declare_parameter("service_timeout", 2.0)
        self.service_timeout = self.get_parameter("service_timeout").value

        # 서비스 콜백 안에서 다른 서비스를 기다려야 하므로 재진입 가능한 그룹 + 멀티스레드 실행기 사용
        self.group = ReentrantCallbackGroup()
        self.client = self.create_client(
            SetPrimAttribute, "/set_prim_attribute", callback_group=self.group
        )
        self.pub_state = self.create_publisher(String, "/duckie/led_state", 10)
        self.current = None

        for name in COLORS:
            self.create_service(
                Trigger,
                f"/duckie_led_control/{name}",
                self._make_handler(name),
                callback_group=self.group,
            )
        self.get_logger().info(
            "duckie_led 시작: /duckie_led_control/{red,green,blue,off} -> " + LED_PRIM
        )

    def _make_handler(self, name):
        def handler(request, response):
            ok, msg = self.set_color(name)
            response.success = ok
            response.message = msg
            return response
        return handler

    def set_color(self, name):
        if not self.client.wait_for_service(timeout_sec=self.service_timeout):
            return False, "/set_prim_attribute 없음 (Isaac Sim Play 중인지, ROS2 Service Prim 그래프가 있는지 확인)"

        req = SetPrimAttribute.Request()
        req.path = LED_PRIM
        req.attribute = COLOR_ATTR
        req.value = color_to_json(COLORS[name])

        future = self.client.call_async(req)
        deadline = time.monotonic() + self.service_timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return False, "Isaac Sim 응답 시간 초과"

        result = future.result()
        if result is None or not result.success:
            detail = result.message if result is not None else "응답 없음"
            return False, f"색 변경 실패: {detail}"

        self.current = name
        self.pub_state.publish(String(data=name))
        self.get_logger().info(f"LED -> {name}")
        return True, f"LED {name}"


def main():
    rclpy.init()
    node = DuckieLed()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
