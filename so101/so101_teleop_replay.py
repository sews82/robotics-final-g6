#!/usr/bin/env python3
"""R4 원격조작(녹화 재생): 리더팔 녹화 CSV를 rad로 바꿔 녹화 속도 그대로 SO-101에 보낸다.

  구독  /so101/joint_states   sensor_msgs/JointState  (시작 자세 읽기)
  발행  /so101/teleop_cmd     sensor_msgs/JointState  (rad) → so101_mode_mux가 teleop 모드일 때만 /so101/joint_command로 넘김
  서비스 /so101_teleop/start  std_srvs/Trigger  (처음부터 다시 재생)

순서: 현재 자세 → (ramp_time 동안 부드럽게) → 첫 샘플 → 녹화 시간표대로 재생 → 마지막 자세 유지
실행 예:
  python3 so101_teleop_replay.py --ros-args -p csv:=r4_leader_calib.csv
  (mux 없이 바로 보내려면 -p cmd_topic:=/so101/joint_command)
"""
import csv
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from teleop_convert import JOINTS, DEFAULT_CALIB, convert, load_calib, read_leader_csv, smoothstep


class TeleopReplay(Node):
    def __init__(self):
        super().__init__("so101_teleop_replay")
        self.declare_parameter("csv", "")
        self.declare_parameter("calib", DEFAULT_CALIB)
        self.declare_parameter("state_topic", "/so101/joint_states")
        self.declare_parameter("cmd_topic", "/so101/teleop_cmd")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("speed", 1.0)       # 재생 배속 (0.5 = 절반 속도)
        self.declare_parameter("ramp_time", 2.0)   # 현재 자세 → 첫 샘플 이동 시간 [s]
        self.declare_parameter("auto_start", True)
        self.declare_parameter("log_dir", os.getcwd())
        g = lambda n: self.get_parameter(n).value

        path = g("csv")
        if not path:
            raise SystemExit("csv 파라미터가 필요합니다: -p csv:=녹화파일.csv")
        calib = load_calib(g("calib"))
        rows = read_leader_csv(path)
        self.times = [t for t, _ in rows]
        self.cmds, n_clip = [], {}
        for _, s in rows:
            q, clipped = convert(s, calib)
            self.cmds.append(q)
            for j in clipped:
                n_clip[j] = n_clip.get(j, 0) + 1
        self.get_logger().info(f"{os.path.basename(path)}: {len(rows)}개, {self.times[-1]:.1f} s. 한계에서 잘린 샘플 {n_clip or '없음'}")

        self.speed, self.ramp = float(g("speed")), float(g("ramp_time"))
        self.pub = self.create_publisher(JointState, g("cmd_topic"), 10)
        self.create_subscription(JointState, g("state_topic"), self.on_state, 10)
        self.create_service(Trigger, "/so101_teleop/start", self.on_start)
        self.state = None          # 최근 관절값 (JOINTS 순서)
        self.t0 = None             # 재생 시작 시각 (wall)
        self.start_pose = None
        self.k = 0
        self.wait_logged = False

        stem = os.path.splitext(os.path.basename(path))[0]
        self.log_path = os.path.join(g("log_dir"), f"teleop_{stem}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self.log = open(self.log_path, "w", newline="")
        self.logw = csv.writer(self.log)
        self.logw.writerow(["wall_t", "phase", "sample"] + [f"cmd_{j}" for j in JOINTS] + [f"state_{j}" for j in JOINTS])
        self.pending_start = bool(g("auto_start"))
        self.create_timer(1.0 / float(g("rate")), self.tick)

    def on_state(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.state = [d[j] for j in JOINTS]

    def on_start(self, req, res):
        self.pending_start, self.t0 = True, None
        res.success, res.message = True, "재생을 처음부터 시작합니다"
        return res

    def tick(self):
        if self.pending_start:
            if self.state is None:
                if not self.wait_logged:
                    self.get_logger().info("/so101/joint_states 기다리는 중... (Isaac Sim Play 확인)")
                    self.wait_logged = True
                return
            self.pending_start = False
            self.start_pose, self.t0, self.k = list(self.state), time.monotonic(), 0
            self.get_logger().info(f"재생 시작 (준비 이동 {self.ramp:.1f} s, 배속 {self.speed})")
        if self.t0 is None:
            return
        el = time.monotonic() - self.t0
        if el < self.ramp:
            phase, q = "ramp", smoothstep(self.start_pose, self.cmds[0], el / self.ramp)
        else:
            tr = (el - self.ramp) * self.speed
            while self.k + 1 < len(self.times) and self.times[self.k + 1] <= tr:
                self.k += 1
            if self.k + 1 < len(self.times):   # 두 샘플 사이 선형 보간 (30 Hz → rate Hz)
                a, b = self.times[self.k], self.times[self.k + 1]
                s = (tr - a) / (b - a)
                q = [x + (y - x) * s for x, y in zip(self.cmds[self.k], self.cmds[self.k + 1])]
                phase = "play"
            else:
                q, phase = self.cmds[-1], "hold"
                if self.t0 is not None and not getattr(self, "done_logged", False):
                    self.get_logger().info(f"재생 끝 → 마지막 자세 유지. 로그: {self.log_path}")
                    self.done_logged = True
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [float(v) for v in q]
        self.pub.publish(msg)
        if phase != "hold":
            self.done_logged = False
            st = self.state or [float("nan")] * len(JOINTS)
            self.logw.writerow([f"{el:.4f}", phase, self.k] + [f"{v:.5f}" for v in q] + [f"{v:.5f}" for v in st])

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = TeleopReplay()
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
