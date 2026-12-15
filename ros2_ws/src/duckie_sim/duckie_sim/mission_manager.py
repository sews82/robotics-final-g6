#!/usr/bin/env python3
"""통합 미션 관리 노드 (기말 프로젝트 R6)

상태 전이
  START ──(LED off, /line_follower/restart 호출)──▶ DRIVING
  DRIVING ──/mission/arrived=True──▶ (LED green) ──/mission/load_start=True──▶ LOADING
  LOADING ──/mission/loaded=True──▶ (LED blue) ──▶ DONE
  DRIVING이 drive_timeout, LOADING이 load_timeout을 넘기면 ──▶ FAILED (LED red, 정지)

신호 중복·순서 처리
  - 각 신호는 그 신호를 기다리는 상태에서 처음 한 번만 처리한다.
  - 다른 상태에서 받은 신호, 같은 신호의 두 번째 수신은 로그만 남기고 무시한다.
  - LED blue는 LOADING 상태에서 /mission/loaded=True를 받은 뒤에만 켠다.

  구독  /mission/arrived (std_msgs/Bool), /mission/loaded (std_msgs/Bool)
  발행  /mission/load_start (std_msgs/Bool), /mission/state (std_msgs/String)
  호출  /duckie_led_control/{off,green,blue,red} (std_srvs/Trigger), /line_follower/restart (std_srvs/Trigger)

실행 (다른 노드가 모두 켜진 뒤 마지막에):
  python3 mission_manager.py
"""
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self.declare_parameter("drive_timeout", 300.0)   # [s] 실제 시간 (실습실 PC 실시간 비율 약 0.4)
        self.declare_parameter("load_timeout", 120.0)    # [s]
        self.declare_parameter("service_wait", 10.0)     # 서비스가 뜰 때까지 기다리는 시간 [s]
        self.drive_timeout = self.get_parameter("drive_timeout").value
        self.load_timeout = self.get_parameter("load_timeout").value
        self.service_wait = self.get_parameter("service_wait").value

        self.cb = ReentrantCallbackGroup()
        self.led = {c: self.create_client(Trigger, f"/duckie_led_control/{c}", callback_group=self.cb)
                    for c in ("off", "green", "blue", "red")}
        self.restart_cli = self.create_client(Trigger, "/line_follower/restart", callback_group=self.cb)
        self.load_pub = self.create_publisher(Bool, "/mission/load_start", 10)
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.create_subscription(Bool, "/mission/arrived", self.on_arrived, 10, callback_group=self.cb)
        self.create_subscription(Bool, "/mission/loaded", self.on_loaded, 10, callback_group=self.cb)

        self.state, self.t_state, self.t0 = "START", time.monotonic(), time.monotonic()
        self.log_times = {}
        self.lock = threading.Lock()   # 같은 신호가 동시에 두 번 와도 한 번만 처리
        self.create_timer(0.5, self.tick, callback_group=self.cb)

    # ---------------- 도우미
    def set_state(self, s):
        now = time.monotonic()
        self.get_logger().info(f"[{now - self.t0:7.1f} s] 상태 {self.state} → {s}")
        self.log_times[s] = now - self.t0
        self.state, self.t_state = s, now
        self.state_pub.publish(String(data=s))

    def call(self, client, name):
        if not client.wait_for_service(timeout_sec=self.service_wait):
            self.get_logger().error(f"서비스 {name} 없음")
            return False
        fut = client.call_async(Trigger.Request())
        t_end = time.monotonic() + self.service_wait
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.02)
        ok = fut.done() and fut.result() is not None and fut.result().success
        self.get_logger().info(f"   {name}: {'성공' if ok else '실패'}")
        return ok

    def led_set(self, color):
        return self.call(self.led[color], f"LED {color}")

    # ---------------- 상태 기계
    def tick(self):
        if self.state == "START":
            self.state = "STARTING"           # tick이 겹쳐 두 번 시작하지 않게
            self.led_set("off")
            if self.call(self.restart_cli, "/line_follower/restart"):
                self.set_state("DRIVING")
            else:
                self.fail("line_follower를 시작하지 못함")
        elif self.state == "DRIVING" and time.monotonic() - self.t_state > self.drive_timeout:
            self.fail("주행 시간 초과")
        elif self.state == "LOADING" and time.monotonic() - self.t_state > self.load_timeout:
            self.fail("적재 시간 초과")

    def on_arrived(self, msg):
        if not msg.data:
            return
        with self.lock:
            if self.state != "DRIVING":
                self.get_logger().warn(f"/mission/arrived 무시 (현재 상태 {self.state})")
                return
            self.set_state("ARRIVED")
        self.led_set("green")
        self.load_pub.publish(Bool(data=True))
        self.set_state("LOADING")

    def on_loaded(self, msg):
        if not msg.data:
            return
        with self.lock:
            if self.state != "LOADING":
                self.get_logger().warn(f"/mission/loaded 무시 (현재 상태 {self.state})")
                return
            self.state = "FINISHING"
        self.led_set("blue")
        self.set_state("DONE")
        t = self.log_times
        self.get_logger().info(
            f"미션 완료: 주행 {t.get('ARRIVED', 0) - t.get('DRIVING', 0):.1f} s, "
            f"적재 {t.get('DONE', 0) - t.get('LOADING', 0):.1f} s, 전체 {t.get('DONE', 0):.1f} s")

    def fail(self, why):
        self.get_logger().error(f"실패: {why}")
        self.led_set("red")
        self.set_state("FAILED")


def main():
    rclpy.init()
    node = MissionManager()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
