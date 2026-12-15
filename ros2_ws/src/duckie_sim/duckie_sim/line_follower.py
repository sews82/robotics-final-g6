#!/usr/bin/env python3
"""Duckiebot 라인 추종 노드 (기말 프로젝트 R2, ROS 2 Humble)

카메라 영상 → 검은 라인·빨간 정지선 검출(HSV 임계값) → 조향·정지 규칙 → cmd_vel

  구독  /duckie/camera/image_raw   sensor_msgs/Image (rgb8)
  발행  /duckie/cmd_vel            geometry_msgs/Twist
        /duckie/line_debug         sensor_msgs/Image (rgb8, 검출 결과 그림, 보고서 캡처용)
        /mission/arrived           std_msgs/Bool (정지선에서 멈추면 True)
  서비스 /line_follower/restart    std_srvs/Trigger (다시 FOLLOW 상태로)

상태
  검은 라인 = 관심 영역에서 바닥 밝기보다 black_delta 이상 어두운 픽셀 (조명이 바뀌어도 동작)
  FOLLOW  라인 보임 → 전진 + ω = -K·e (e = 라인 중심 x - 화면 가운데 x [픽셀])
  SEARCH  라인 안 보임 → 전진하지 않고 마지막으로 본 쪽으로 제자리 회전, search_timeout 지나면 STOP
  ARRIVED 빨간 정지선(가장 큰 빨간 덩어리)이 화면 아래쪽(stop_y)까지 내려오면 정지, /mission/arrived 발행
  IDLE    start_enabled:=false로 시작하면 /line_follower/restart를 받을 때까지 정지
  STOP    라인을 끝내 못 찾음 → 정지
"""
import numpy as np
import cv2

# ---------------------------------------------------------------- 영상처리 (ROS 없이 테스트 가능)
DEFAULTS = dict(
    v_forward=0.08,       # 직진 속도 [m/s]
    v_slow=0.04,          # 정지선이 보이면 감속 [m/s]
    k_steer=0.004,        # 조향 이득 K [rad/s per pixel]
    max_omega=1.0,        # ω 한계 [rad/s]
    roi_top=0.55,         # 관심 영역: 화면 높이의 55% 지점부터 맨 아래까지
    black_delta=40,       # 상대 임계값: 바닥 밝기(관심 영역 V의 75% 값)보다 40 이상 어두우면 검은색 (0이면 끄기)
    black_v_max=70,       # black_delta=0일 때만 쓰는 고정 임계값: V <= 70
    black_s_max=255,      # (필요하면 채도도 제한)
    min_line_px=300,      # 관심 영역에서 이만큼 검은 픽셀이 있어야 "라인 있음"
    red_s_min=120,        # 빨간색: 채도 >= 120, 밝기 >= 70, 색상 0~10 또는 170~179
    red_v_min=70,
    min_red_px=200,       # 이만큼 빨간 픽셀이 있어야 "정지선 보임"
    stop_y=0.80,          # 정지선 중심이 화면 높이의 80% 아래로 내려오면 정지
    search_omega=0.6,     # 라인 잃었을 때 제자리 회전 속도 [rad/s]
    search_timeout=6.0,   # 이 시간 동안 못 찾으면 STOP [s]
    start_enabled=True,   # False면 IDLE(정지)로 시작, /line_follower/restart를 받아야 출발 (R6 mission manager용)
)


def rgb_from_msg(height, width, step, data):
    """sensor_msgs/Image(rgb8) 바이트 → (h, w, 3) uint8 배열 (cv_bridge 없이)"""
    buf = np.frombuffer(data, dtype=np.uint8).reshape(height, step)
    return buf[:, : width * 3].reshape(height, width, 3)


def detect(rgb, p):
    """검은 라인 중심과 빨간 정지선 위치를 찾는다.

    반환: dict(line_found, cx, err, n_black, red_found, red_y, n_red, roi_y0, black_mask, red_mask)
      cx, err: 픽셀 / red_y: 화면 높이에 대한 비율(0=위, 1=아래)
    """
    h, w = rgb.shape[:2]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)

    # 검은 라인: 관심 영역(화면 아래쪽)만
    y0 = int(h * p["roi_top"])
    roi = hsv[y0:]
    if p["black_delta"] > 0:
        floor_v = float(np.percentile(roi[:, :, 2], 75))       # 바닥 밝기 기준값
        v_thr = int(max(0.0, floor_v - p["black_delta"]))
    else:
        floor_v, v_thr = None, int(p["black_v_max"])
    black = cv2.inRange(roi, (0, 0, 0), (179, p["black_s_max"], v_thr))
    n_black = int(cv2.countNonZero(black))
    line_found = n_black >= p["min_line_px"]
    cx = err = None
    if line_found:
        m = cv2.moments(black, binaryImage=True)
        cx = m["m10"] / m["m00"]
        err = cx - w / 2.0

    # 빨간 정지선: 화면 전체 (빨강은 색상환 양 끝 0 근처와 179 근처에 있음)
    lo = cv2.inRange(hsv, (0, p["red_s_min"], p["red_v_min"]), (10, 255, 255))
    hi = cv2.inRange(hsv, (170, p["red_s_min"], p["red_v_min"]), (179, 255, 255))
    red = cv2.bitwise_or(lo, hi)
    # 가장 큰 빨간 덩어리만 정지선으로 본다 (R6: 옆에 놓인 빨간 큐브가 보여도 정지선 위치가 흔들리지 않게)
    n_lab, labels, stats, cents = cv2.connectedComponentsWithStats(red, connectivity=8)
    n_red, red_y = 0, None
    if n_lab > 1:
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        n_red = int(stats[k, cv2.CC_STAT_AREA])
        red = np.where(labels == k, 255, 0).astype(np.uint8)
    red_found = n_red >= p["min_red_px"]
    if red_found:
        red_y = float(cents[k][1]) / h

    return dict(line_found=line_found, cx=cx, err=err, n_black=n_black, floor_v=floor_v, v_thr=v_thr,
                red_found=red_found, red_y=red_y, n_red=n_red, roi_y0=y0,
                black_mask=black, red_mask=red)


class Controller:
    """상태 기계. step()은 (state, v, omega)를 돌려준다. 시간 t는 초."""

    def __init__(self, p):
        self.p = p
        self.state = "FOLLOW" if p.get("start_enabled", True) else "IDLE"
        self.last_err_sign = 1.0     # 마지막으로 본 라인 방향 (+ = 오른쪽)
        self.lost_since = None

    def restart(self):
        self.state = "FOLLOW"
        self.lost_since = None

    def step(self, det, t):
        p = self.p
        if self.state in ("ARRIVED", "STOP", "IDLE"):
            return self.state, 0.0, 0.0

        # 1) 정지선이 충분히 가까우면 도착
        if det["red_found"] and det["red_y"] >= p["stop_y"]:
            self.state = "ARRIVED"
            return self.state, 0.0, 0.0

        # 2) 라인 보임 → 따라가기
        if det["line_found"]:
            self.state = "FOLLOW"
            self.lost_since = None
            if det["err"] != 0:
                self.last_err_sign = 1.0 if det["err"] > 0 else -1.0
            omega = float(np.clip(-p["k_steer"] * det["err"], -p["max_omega"], p["max_omega"]))
            v = p["v_slow"] if det["red_found"] else p["v_forward"]
            return self.state, v, omega

        # 3) 라인 안 보임 → 전진 금지, 제자리 회전으로 찾기
        if self.lost_since is None:
            self.lost_since = t
        if t - self.lost_since > p["search_timeout"]:
            self.state = "STOP"
            return self.state, 0.0, 0.0
        self.state = "SEARCH"
        # 라인이 오른쪽(err>0)에서 사라졌으면 오른쪽(ω<0)으로 돈다
        return self.state, 0.0, -self.last_err_sign * p["search_omega"]


def draw_debug(rgb, det, state, v, omega):
    """검출 결과 그림 (rgb). 보고서 캡처용."""
    img = rgb.copy()
    h, w = img.shape[:2]
    y0 = det["roi_y0"]
    tint = img[y0:].copy()
    tint[det["black_mask"] > 0] = (0, 255, 255)          # 검은 라인으로 판단한 픽셀 = 하늘색
    img[y0:] = tint
    img[det["red_mask"] > 0] = (255, 0, 255)             # 빨간 선으로 판단한 픽셀 = 자홍색
    cv2.rectangle(img, (0, y0), (w - 1, h - 1), (255, 255, 0), 2)   # 관심 영역
    cv2.line(img, (w // 2, y0), (w // 2, h - 1), (0, 255, 0), 1)     # 화면 가운데
    if det["cx"] is not None:
        cv2.circle(img, (int(det["cx"]), (y0 + h) // 2), 8, (255, 0, 0), -1)  # 라인 중심
    cv2.putText(img, f"{state} v={v:.2f} w={omega:+.2f}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
    if det["err"] is not None:
        cv2.putText(img, f"e={det['err']:+.0f}px", (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
    if det["red_y"] is not None:
        cv2.putText(img, f"red_y={det['red_y']:.2f}", (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
    return img


# ---------------------------------------------------------------- ROS 2 노드
def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger

    class LineFollower(Node):
        def __init__(self):
            super().__init__("line_follower")
            self.p = {k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()}
            self.ctrl = Controller(self.p)
            self.cmd_pub = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
            self.dbg_pub = self.create_publisher(Image, "/duckie/line_debug", 2)
            self.arr_pub = self.create_publisher(Bool, "/mission/arrived", 10)
            self.create_subscription(Image, "/duckie/camera/image_raw", self.on_image, 2)
            self.create_service(Trigger, "/line_follower/restart", self.on_restart)
            self.prev_state = None
            self.frame = 0
            self.get_logger().info("line_follower 시작: " + str(self.p))

        def on_restart(self, req, res):
            self.ctrl.restart()
            self.arr_pub.publish(Bool(data=False))
            res.success, res.message = True, "FOLLOW 상태로 다시 시작"
            return res

        def on_image(self, msg):
            if msg.encoding != "rgb8":
                self.get_logger().warn(f"rgb8이 아님: {msg.encoding}", throttle_duration_sec=5.0)
                return
            rgb = rgb_from_msg(msg.height, msg.width, msg.step, msg.data)
            t = self.get_clock().now().nanoseconds * 1e-9
            det = detect(rgb, self.p)
            state, v, omega = self.ctrl.step(det, t)

            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, omega
            self.cmd_pub.publish(cmd)

            if state != self.prev_state:
                self.get_logger().info(
                    f"상태 {self.prev_state} → {state} (바닥 V {det['floor_v']}, 임계 V {det['v_thr']}, "
                    f"검은 px {det['n_black']}, 빨간 px {det['n_red']}, "
                    f"red_y {det['red_y']})")
                if state == "ARRIVED":
                    self.arr_pub.publish(Bool(data=True))
                self.prev_state = state

            self.frame += 1
            if self.frame % 3 == 0 and self.dbg_pub.get_subscription_count() > 0:
                dbg = draw_debug(rgb, det, state, v, omega)
                out = Image()
                out.header = msg.header
                out.height, out.width = dbg.shape[:2]
                out.encoding, out.step = "rgb8", dbg.shape[1] * 3
                out.data = dbg.tobytes()
                self.dbg_pub.publish(out)

    rclpy.init()
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ctrl+C를 누르면 rclpy가 먼저 통신을 닫을 수 있어서, 닫혔으면 정지 명령은 건너뛴다
        # (그래도 duckie_drive.py가 0.5 s 동안 명령이 없으면 바퀴를 멈춤)
        try:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
