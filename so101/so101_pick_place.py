#!/usr/bin/env python3
"""SO-101 경로점 Pick-and-Place 노드 (기말 프로젝트 R3, R6의 적재 단계)

  구독  /so101/joint_states      sensor_msgs/JointState  (Isaac Sim Joint States 그래프, rad)
        /mission/load_start      std_msgs/Bool           (True 받으면 시작 — R6 mission manager용)
  발행  /so101/joint_command     sensor_msgs/JointState  (position, rad, rate Hz)
        /mission/loaded          std_msgs/Bool           (경로점 실행이 끝나면 True 1회)
  서비스 /so101_pick_place/start  std_srvs/Trigger  (사람이 시작)
        /so101_pick_place/reset  std_srvs/Trigger  (DONE → IDLE, 다시 시작 가능)

동작
  - 경로점 파일(so101_waypoints.json)의 관절각을 차례로 명령한다 (관절 공간 보간).
  - 경로점 사이: 현재 명령값 → 다음 경로점을 move_time 동안 smoothstep(3s²−2s³)으로 보간.
  - 각 경로점 도착 판정: 팔 관절 5개 오차가 모두 arrive_tol 이하 (그리퍼는 큐브에 막혀 목표에 못 가므로 제외).
    arrive_timeout 안에 도착하지 못하면 경고를 남기고 다음으로 넘어간다.
  - 그리퍼만 바뀌는 경로점은 gripper_wait 동안 기다린다.
  - 신호 중복 방지: RUNNING/DONE 중에 오는 시작 신호는 무시하고 로그만 남긴다. reset 후에만 다시 시작.
  - 모든 명령과 측정값을 CSV로 저장 (R3 증빙: 관절 명령 로그).

실행
  python3 so101_pick_place.py --ros-args -p waypoints_file:=so101_waypoints.json -p auto_start:=true
  한 경로점에서 멈추기(경로점 조정용): -p stop_after:=3
"""
import csv
import json
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

ARM = 5  # 앞의 5개 = 팔, 6번째 = 그리퍼


def smoothstep(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


def interp(a, b, s):
    k = smoothstep(s)
    return [x + (y - x) * k for x, y in zip(a, b)]


class PickPlace(Node):
    def __init__(self):
        super().__init__("so101_pick_place")
        here = os.path.dirname(os.path.abspath(__file__))
        self.declare_parameter("waypoints_file", os.path.join(here, "so101_waypoints.json"))
        self.declare_parameter("state_topic", "/so101/joint_states")
        self.declare_parameter("cmd_topic", "/so101/joint_command")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("move_time", 2.5)        # 경로점 사이 보간 시간 [s]
        self.declare_parameter("gripper_wait", 1.5)     # 그리퍼 열고 닫을 때 기다림 [s]
        self.declare_parameter("arrive_tol", 0.05)      # [rad] ≈ 2.9°
        self.declare_parameter("arrive_timeout", 6.0)   # [s]
        self.declare_parameter("auto_start", False)
        self.declare_parameter("stop_after", 0)         # 0이면 끝까지, N이면 N번 경로점에서 멈춤
        self.declare_parameter("log_dir", os.getcwd())
        g = lambda n: self.get_parameter(n).value

        with open(g("waypoints_file")) as f:
            spec = json.load(f)
        self.joints = spec["joints"]
        self.wps = spec["waypoints"]
        self.move_time, self.gripper_wait = g("move_time"), g("gripper_wait")
        self.tol, self.timeout, self.stop_after = g("arrive_tol"), g("arrive_timeout"), g("stop_after")

        self.cmd_pub = self.create_publisher(JointState, g("cmd_topic"), 10)
        self.loaded_pub = self.create_publisher(Bool, "/mission/loaded", 10)
        self.create_subscription(JointState, g("state_topic"), self.on_state, 10)
        self.create_subscription(Bool, "/mission/load_start", self.on_load_start, 10)
        self.create_service(Trigger, "/so101_pick_place/start", self.srv_start)
        self.create_service(Trigger, "/so101_pick_place/reset", self.srv_reset)

        self.state = "IDLE"
        self.meas = None          # 측정 관절각 (self.joints 순서)
        self.cmd = None           # 마지막 명령
        self.seg = None           # (시작값, 목표값, 시작시각, 경로점 dict)
        self.want_start = bool(g("auto_start"))
        self.t0 = None

        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(g("log_dir"), f"so101_cmd_log_{stamp}.csv")
        self.log_f = open(self.log_path, "w", newline="")
        self.log = csv.writer(self.log_f)
        self.log.writerow(["t", "state", "waypoint"] + [f"cmd_{j}" for j in self.joints] + [f"meas_{j}" for j in self.joints])

        self.create_timer(1.0 / g("rate"), self.tick)
        self.get_logger().info(f"경로점 {len(self.wps)}개, 관절 {self.joints}, 로그 {self.log_path}")

    # ---------------- 입력
    def on_state(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in self.joints):
            self.meas = [msg.position[idx[j]] for j in self.joints]

    def request_start(self, who):
        if self.state != "IDLE":
            self.get_logger().warn(f"{who}: 지금 {self.state} 상태라 시작 신호를 무시합니다")
            return False
        self.want_start = True
        return True

    def on_load_start(self, msg):
        if msg.data:
            self.request_start("/mission/load_start")

    def srv_start(self, req, res):
        res.success = self.request_start("start 서비스")
        res.message = "시작" if res.success else f"무시됨 (상태 {self.state})"
        return res

    def srv_reset(self, req, res):
        if self.state == "RUNNING":
            res.success, res.message = False, "실행 중에는 reset 할 수 없습니다"
        else:
            self.state, self.want_start = "IDLE", False
            res.success, res.message = True, "IDLE"
        return res

    # ---------------- 실행
    def begin_segment(self, k):
        wp = self.wps[k]
        start = list(self.cmd)
        self.seg = dict(k=k, a=start, b=list(wp["positions"]), t=time.monotonic(), arrived_at=None)
        arm_moves = any(abs(x - y) > 1e-4 for x, y in zip(start[:ARM], wp["positions"][:ARM]))
        self.seg["dur"] = self.move_time if arm_moves else 0.3
        self.get_logger().info(f"→ {wp['id']:2d} {wp['name']:<11s} {wp.get('note', '')}")

    def tick(self):
        now = time.monotonic()
        if self.state == "IDLE":
            if self.want_start and self.meas is not None:
                self.want_start = False
                self.state, self.t0 = "RUNNING", now
                self.cmd = list(self.meas)          # 현재 자세에서 출발 (갑자기 튀지 않게)
                self.begin_segment(0)
            elif self.cmd is None:
                return
        if self.state == "RUNNING":
            s = self.seg
            elapsed = now - s["t"]
            self.cmd = interp(s["a"], s["b"], elapsed / s["dur"])
            if elapsed >= s["dur"]:
                arm_ok = self.meas is not None and all(
                    abs(m - c) <= self.tol for m, c in zip(self.meas[:ARM], s["b"][:ARM]))
                gripper_only = all(abs(x - y) < 1e-4 for x, y in zip(s["a"][:ARM], s["b"][:ARM]))
                if s["arrived_at"] is None and (arm_ok or elapsed - s["dur"] > self.timeout):
                    if not arm_ok:
                        err = max(abs(m - c) for m, c in zip(self.meas[:ARM], s["b"][:ARM])) if self.meas else float("nan")
                        self.get_logger().warn(f"   경로점 {self.wps[s['k']]['id']} 도착 시간 초과 (최대 오차 {err:.3f} rad) → 다음으로")
                    s["arrived_at"] = now
                wait = self.gripper_wait if gripper_only else 0.0
                if s["arrived_at"] is not None and now - s["arrived_at"] >= wait:
                    k = s["k"] + 1
                    if self.stop_after and self.wps[s["k"]]["id"] >= self.stop_after:
                        self.state = "HOLD"
                        self.get_logger().info(f"경로점 {self.wps[s['k']]['id']}에서 멈춤 (stop_after). Ctrl+C로 끝내기")
                    elif k >= len(self.wps):
                        self.state = "DONE"
                        self.loaded_pub.publish(Bool(data=True))
                        self.get_logger().info(f"완료 ({now - self.t0:.1f} s) → /mission/loaded = True")
                    else:
                        self.begin_segment(k)
        # 명령은 계속 보낸다 (HOLD, DONE 포함: 마지막 자세 유지)
        if self.cmd is not None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.joints)
            msg.position = [float(v) for v in self.cmd]
            self.cmd_pub.publish(msg)
            wp = self.wps[self.seg["k"]]["id"] if self.seg else 0
            meas = self.meas if self.meas is not None else [float("nan")] * len(self.joints)
            self.log.writerow([f"{now:.3f}", self.state, wp] + [f"{v:.4f}" for v in self.cmd] + [f"{v:.4f}" for v in meas])

    def close(self):
        self.log_f.close()


def main():
    rclpy.init()
    node = PickPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
