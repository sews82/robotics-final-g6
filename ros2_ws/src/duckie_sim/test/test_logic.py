"""ROS 없이 돌아가는 단위 시험: python3 -m pytest test/  (numpy, opencv-python 필요)"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "duckie_sim"))
import line_follower as lf  # noqa: E402

P = dict(lf.DEFAULTS)
W, H = 640, 480


def frame(line_x=None, red_y=None, floor=190, line_v=10):
    img = np.full((H, W, 3), floor, np.uint8)
    if line_x is not None:
        cv2.line(img, (int(line_x), H), (int(W / 2 + (line_x - W / 2) * 0.4), 0), (line_v,) * 3, 50)
    if red_y is not None:
        y = int(red_y * H)
        cv2.rectangle(img, (150, y - 15), (490, y + 15), (230, 13, 13), -1)
    return img


def test_centered_line_goes_straight():
    d = lf.detect(frame(320), P)
    state, v, w = lf.Controller(P).step(d, 0.0)
    assert d["line_found"] and abs(d["err"]) < 5 and state == "FOLLOW" and v == P["v_forward"] and abs(w) < 0.02


def test_steering_sign():
    c = lf.Controller(P)
    assert c.step(lf.detect(frame(450), P), 0.0)[2] < 0   # 라인이 오른쪽 -> 오른쪽(ω<0)으로
    assert c.step(lf.detect(frame(180), P), 0.1)[2] > 0   # 라인이 왼쪽 -> 왼쪽(ω>0)으로


def test_lost_line_never_moves_forward_then_stops():
    c = lf.Controller(P)
    c.step(lf.detect(frame(180), P), 0.0)
    state, v, w = c.step(lf.detect(frame(None), P), 1.0)
    assert state == "SEARCH" and v == 0.0 and w > 0
    state, v, w = c.step(lf.detect(frame(None), P), 1.0 + P["search_timeout"] + 0.1)
    assert state == "STOP" and v == 0.0 and w == 0.0


def test_stop_line_slow_then_arrive_and_stay():
    c = lf.Controller(P)
    assert c.step(lf.detect(frame(320, red_y=0.4), P), 0)[1] == P["v_slow"]
    assert c.step(lf.detect(frame(320, red_y=0.85), P), 1)[0] == "ARRIVED"
    assert c.step(lf.detect(frame(320), P), 2)[:2] == ("ARRIVED", 0.0)
    c.restart()
    assert c.step(lf.detect(frame(320), P), 3)[0] == "FOLLOW"


def test_relative_threshold_handles_overexposure():
    # 과다 노출: 바닥 230~254, 라인 170 (실습실 PC에서 실제로 측정된 상황과 비슷하게)
    img = np.repeat(np.linspace(230, 254, W).astype(np.uint8)[None, :, None], H, 0).repeat(3, 2)
    cv2.line(img, (320, H), (320, 0), (170, 170, 170), 118)
    d = lf.detect(img, P)
    assert d["line_found"] and abs(d["err"]) < 2
    absolute = dict(P, black_delta=0)
    assert not lf.detect(img, absolute)["line_found"]


def test_rgb_from_msg_with_row_padding():
    img = frame(300)
    step = W * 3 + 64
    buf = np.zeros((H, step), np.uint8)
    buf[:, : W * 3] = img.reshape(H, W * 3)
    assert np.array_equal(lf.rgb_from_msg(H, W, step, buf.tobytes()), img)


def test_red_cube_beside_track_does_not_move_stop_line():
    # 정지선(넓은 빨간 띠, 화면 아래쪽)과 작은 빨간 큐브(화면 위쪽)가 함께 보일 때 red_y는 정지선 기준
    img = frame(320, red_y=0.82)
    cv2.rectangle(img, (560, 100), (590, 125), (230, 13, 13), -1)
    d = lf.detect(img, P)
    assert d["red_found"] and abs(d["red_y"] - 0.82) < 0.01
    # 큐브만 보이면 (작아서) 정지선으로 보지 않음
    img2 = frame(320)
    cv2.rectangle(img2, (560, 100), (570, 110), (230, 13, 13), -1)
    assert not lf.detect(img2, P)["red_found"]


def test_idle_until_restart():
    c = lf.Controller(dict(P, start_enabled=False))
    assert c.step(lf.detect(frame(320), P), 0)[:3] == ("IDLE", 0.0, 0.0)
    c.restart()
    assert c.step(lf.detect(frame(320), P), 1)[0] == "FOLLOW"
