"""R4 리더팔 값 → Isaac Sim SO-101 관절 명령 [rad] 변환 (ROS 없이도 쓰는 순수 함수)

리더팔 (LeRobot 0.7.0, SO101Leader, use_degrees=True)
  팔 5관절  {joint}.pos  [deg]   0° = 보정 때 기록한 움직임 범위의 가운데
  gripper.pos           [0~100]  0 = 닫힘, 100 = 완전히 열림

변환식
  팔:     q[rad] = sign × deg × π/180 + offset[rad]   → 관절 한계 안으로 자름
  그리퍼: q[rad] = closed + (값/100) × (open − closed)
"""
import csv
import json
import math
import os

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINTS = ARM + ["gripper"]
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIB = os.path.join(HERE, "teleop_calib.json")


def load_calib(path=DEFAULT_CALIB):
    with open(path) as f:
        return json.load(f)


def convert(sample, calib):
    """sample: {'shoulder_pan.pos': deg, ..., 'gripper.pos': 0~100} → (q 목록[rad], 잘린 관절 이름 목록)"""
    q, clipped = [], []
    for j in ARM:
        c = calib["arm"][j]
        v = c["sign"] * math.radians(float(sample[f"{j}.pos"])) + c["offset_rad"]
        lo, hi = calib["limits_rad"][j]
        if v < lo or v > hi:
            clipped.append(j)
            v = min(max(v, lo), hi)
        q.append(v)
    g = calib["gripper"]
    frac = min(max(float(sample["gripper.pos"]) / 100.0, 0.0), 1.0)
    q.append(g["closed_rad"] + frac * (g["open_rad"] - g["closed_rad"]))
    return q, clipped


def read_leader_csv(path):
    """리더팔 녹화 CSV(t, shoulder_pan.pos, ..., gripper.pos) → [(t, sample dict)]"""
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append((float(r["t"]), {k: float(v) for k, v in r.items() if k != "t"}))
    if not rows:
        raise ValueError(f"빈 파일: {path}")
    need = [f"{j}.pos" for j in JOINTS]
    miss = [k for k in need if k not in rows[0][1]]
    if miss:
        raise ValueError(f"열이 없음: {miss}")
    t0 = rows[0][0]
    return [(t - t0, s) for t, s in rows]


def smoothstep(a, b, s):
    s = min(max(s, 0.0), 1.0)
    s = s * s * (3 - 2 * s)
    return [x + (y - x) * s for x, y in zip(a, b)]


if __name__ == "__main__":
    # 사용: python3 teleop_convert.py 녹화.csv [출력.csv]  → 변환 결과와 잘림 통계 출력
    import sys
    calib = load_calib()
    rows = read_leader_csv(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else None
    n_clip = {j: 0 for j in ARM}
    lines = []
    for t, s in rows:
        q, clipped = convert(s, calib)
        for j in clipped:
            n_clip[j] += 1
        lines.append([f"{t:.4f}"] + [f"{s[f'{j}.pos']:.3f}" for j in JOINTS] + [f"{v:.5f}" for v in q])
    print(f"{len(rows)}개 샘플, {rows[-1][0]:.2f} s")
    print("한계에서 잘린 샘플 수:", {j: n for j, n in n_clip.items() if n})
    if out:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t"] + [f"{j}_leader" for j in JOINTS] + [f"{j}_cmd_rad" for j in JOINTS])
            w.writerows(lines)
        print("저장:", out)
