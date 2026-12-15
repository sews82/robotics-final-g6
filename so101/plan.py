"""SO-101 Pick-and-Place 경로점 설계 (IK) → so101_waypoints.json

그리퍼 기준점 gripper_frame_link = 고정 턱 끝 (Isaac Sim에서 확인, 12-15).
턱은 고정 턱 → 움직이는 턱 방향(d)으로 벌어지므로, 큐브 중심 C를 두 턱 사이에 두려면
    고정 턱 끝 = C − JAW_OFFSET·d,  높이는 큐브 중심보다 TIP_BELOW 아래
"""
import json, numpy as np
from ik import ik_down, roll_align
from fk import fk, J

CUBE  = np.array([0.05, -0.22, 0.015])   # 큐브(3 cm) 중심, SO-101 base_link 기준 [m]
CARGO = np.array([0.22,  0.00, 0.064])   # 적재함 바닥 윗면 중심
JAW_OFFSET = 0.026    # 고정 턱 끝 → 큐브 중심 (12-15 시험: 2.2 cm는 턱이 큐브 면에 닿아 4 mm 더 띄움)
TIP_BELOW = 0.007     # 고정 턱 끝을 큐브 중심보다 7 mm 아래 (바닥에서 8 mm)
G_OPEN, G_CLOSE = 0.90, -0.10
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]

def open_dir(q5):
    """고정 턱 → 움직이는 턱 방향 (그리퍼 관절 축과 접근축에 수직)"""
    F = fk(list(q5)); T = F["gripper_frame"]; P = F["gripper_link"] @ J["gripper"][0]
    d = np.cross(P[:3, 2], T[:3, 2]); d /= np.linalg.norm(d)
    return d if np.dot(P[:3, 3] - T[:3, 3], d) > 0 else -d

def solve_tool(p, roll):
    q, e, t = ik_down(p, roll=roll); return [*q, roll], e, t

def solve_cube(C, roll):
    """큐브 중심이 C에 오도록 (턱 사이) 고정 턱 끝 목표를 반복 보정"""
    tool = C + [0, 0, -TIP_BELOW]
    for _ in range(4):
        q, e, t = solve_tool(tool, roll)
        tool = C - JAW_OFFSET * open_dir(q) + [0, 0, -TIP_BELOW]
    q, e, t = solve_tool(tool, roll)
    return q, e, t, tool

# wrist_roll: 턱이 큐브 면과 평행하게 (그리퍼 x축을 월드 x에 맞춤)
q, _, _ = ik_down(CUBE); roll, _ = roll_align(q, 0.0)
for _ in range(3):
    q, _, _ = ik_down(CUBE, roll=roll); roll, _ = roll_align(q, 0.0)

pose = {}
def add(name, q, e, t, tool, cube):
    pose[name] = dict(q_deg=[round(float(v), 2) for v in q], tool_target=np.round(tool, 4).tolist(),
                      cube_center=None if cube is None else np.round(cube, 4).tolist(),
                      err_mm=round(float(e) * 1e3, 2), tilt_deg=round(float(t), 1))
q, e, t, tool_g = solve_cube(CUBE, roll); add("grasp", q, e, t, tool_g, CUBE)
pre = tool_g + [0, 0, 0.045]; q, e, t = solve_tool(pre, roll); add("pre_grasp", q, e, t, pre, None)
for name, C in [("lift", CUBE + [0, 0, 0.06]), ("carry", CUBE + [0, 0, 0.13]),
                ("over_cargo", CARGO + [0, 0, 0.09]), ("release", CARGO + [0, 0, 0.061])]:
    q, e, t, tool = solve_cube(C, roll); add(name, q, e, t, tool, C)
pose["home"] = dict(q_deg=[0, 0, 0, 0, 0], tool_target=None, cube_center=None, err_mm=None, tilt_deg=None)

seq = [("home", G_OPEN, "시작 자세, 그리퍼 열기"), ("pre_grasp", G_OPEN, "큐브 옆 4.5 cm 위"), ("grasp", G_OPEN, "수직으로 내려가기 (큐브가 두 턱 사이)"),
       ("grasp", G_CLOSE, "그리퍼 닫기"), ("lift", G_CLOSE, "수직으로 6 cm 들기"), ("carry", G_CLOSE, "13 cm까지 들기"),
       ("over_cargo", G_CLOSE, "적재함 위로 이동"), ("release", G_CLOSE, "적재함 벽 위로 내리기"), ("release", G_OPEN, "그리퍼 열기 (놓기)"),
       ("over_cargo", G_OPEN, "위로 빠지기"), ("home", G_OPEN, "시작 자세")]
wps = [dict(id=i, name=n, positions=[round(float(np.radians(v)), 4) for v in pose[n]["q_deg"]] + [g], note=note)
       for i, (n, g, note) in enumerate(seq, 1)]
LIM = [(-110,110),(-100,100),(-96.83,96.83),(-95,95),(-157.21,162.79),(-10,100)]
for w in wps:
    assert all(lo - 1e-6 <= v <= hi + 1e-6 for v, (lo, hi) in zip(np.degrees(w["positions"]), LIM)), w
json.dump(dict(joints=JOINTS, unit="rad", frame="SO-101 base_link", tool="gripper_frame_link (고정 턱 끝)",
               cube=CUBE.tolist(), cargo_floor=CARGO.tolist(), jaw_offset=JAW_OFFSET, tip_below=TIP_BELOW,
               waypoints=wps, ik=pose), open("so101_waypoints.json", "w"), indent=1, ensure_ascii=False)
print(f"wrist_roll {roll:.1f}°")
for n, d in pose.items():
    print(f"{n:11s} q={d['q_deg']}  고정턱끝 {d['tool_target']}  큐브 {d['cube_center']}  오차 {d['err_mm']} mm  기울기 {d['tilt_deg']}°")
print("관절 한계 ✓")
