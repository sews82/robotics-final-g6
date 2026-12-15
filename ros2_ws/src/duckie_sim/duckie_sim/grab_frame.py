#!/usr/bin/env python3
"""카메라 영상 1장을 저장하고 line_follower의 검출 결과를 숫자로 보여 주는 진단 도구

  python3 grab_frame.py                 → Windows 다운로드 폴더에 frame_raw.png, frame_debug.png 저장
  python3 grab_frame.py --ros-args -p black_delta:=30   (line_follower와 같은 파라미터로 시험)
"""
import os
import sys

import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import line_follower as lf  # noqa: E402

OUT_DIR = os.environ.get("GRAB_OUT_DIR", "/mnt/c/Users/user/Downloads")  # 없으면 현재 폴더에 저장


def report(rgb, p):
    h, w = rgb.shape[:2]
    det = lf.detect(rgb, p)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    roi_v = hsv[det["roi_y0"]:, :, 2]
    print(f"영상 {w}x{h}, 관심 영역 y >= {det['roi_y0']}")
    print("관심 영역 밝기(V) 분포: 최소 {} / 5% {} / 25% {} / 중앙 {} / 최대 {}".format(
        roi_v.min(), *np.percentile(roi_v, [5, 25, 50]).astype(int), roi_v.max()))
    print(f"바닥 밝기 기준 {det['floor_v']} → 임계값 V <= {det['v_thr']}")
    print(f"검은 픽셀: {det['n_black']}개 (기준 {p['min_line_px']}개)"
          f" → 라인 {'있음' if det['line_found'] else '없음'}")
    if det["line_found"]:
        cols = np.where(det["black_mask"].any(axis=0))[0]
        print(f"라인 중심 x = {det['cx']:.1f}, 오차 e = {det['err']:+.1f} px,"
              f" 검은 픽셀이 있는 열 범위 x = {cols.min()} ~ {cols.max()}")
    # 관심 영역 맨 아래 줄과 맨 위 줄에서 어두운 구간 (라인 폭·그림자 확인용)
    for name, row in (("ROI 맨 위 줄", det["roi_y0"]), ("맨 아래 줄", h - 1)):
        dark = np.where(hsv[row, :, 2] <= det["v_thr"])[0]
        span = f"x {dark.min()}~{dark.max()} ({len(dark)} px)" if len(dark) else "없음"
        print(f"  {name} (y={row}) 어두운 픽셀: {span}")
    print(f"빨간 픽셀: {det['n_red']}개 → 정지선 {'보임, red_y = %.2f' % det['red_y'] if det['red_found'] else '안 보임'}")
    return det


def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class Grab(Node):
        def __init__(self):
            super().__init__("grab_frame")
            self.p = {k: self.declare_parameter(k, v).value for k, v in lf.DEFAULTS.items()}
            self.done = False
            self.create_subscription(Image, "/duckie/camera/image_raw", self.cb, 2)

        def cb(self, msg):
            if self.done:
                return
            self.done = True
            rgb = lf.rgb_from_msg(msg.height, msg.width, msg.step, msg.data)
            det = report(rgb, self.p)
            dbg = lf.draw_debug(rgb, det, "GRAB", 0.0, 0.0)
            out = OUT_DIR if os.path.isdir(OUT_DIR) else os.getcwd()
            cv2.imwrite(os.path.join(out, "frame_raw.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            cv2.imwrite(os.path.join(out, "frame_debug.png"), cv2.cvtColor(dbg, cv2.COLOR_RGB2BGR))
            print(f"저장: {out}/frame_raw.png, frame_debug.png")

    rclpy.init()
    node = Grab()
    print("카메라 영상 기다리는 중... (Isaac Sim이 Play 상태여야 함)")
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
