"""R2 트랙 만들기: 검은 라인(직선 → 왼쪽 90° 곡선 → 직선) + 빨간 정지선

Isaac Sim에서 Window > Script Editor 에 붙여 넣고 Run(Ctrl+Enter).
다시 실행하면 /World/track 을 지우고 새로 만든다. (Stop 상태에서 실행)

- 라인은 보이기만 한다 (UsdGeom.Cube만 만들고 충돌·강체 설정을 넣지 않음, 안내문 FAQ Q4)
- 단위 m. Duckiebot이 원점에서 +x를 보고 있다고 가정
"""
import math

from pxr import Gf, Usd, UsdGeom

# ---- 트랙 파라미터 (보고서에 적을 값) ----
TRACK_PATH = "/World/track"
LINE_WIDTH = 0.04        # 검은 라인 폭 [m]
LINE_THICK = 0.002       # 두께 [m] (바닥 위 2 mm)
START_X = -0.30          # 첫 직선 시작 x
STRAIGHT1_END_X = 0.80   # 첫 직선 끝 x (곡선 시작점)
ARC_RADIUS = 0.50        # 곡선 반경 [m]
ARC_DEG = 90.0           # 곡선 각도 (+ = 왼쪽)
ARC_SEGMENTS = 18        # 곡선을 나눌 조각 수 (5°씩)
STRAIGHT2_LEN = 1.05     # 곡선 뒤 직선 길이
STOP_DIST = 0.90         # 곡선 끝에서 정지선 중심까지 거리
STOP_DEPTH = 0.04        # 정지선 두께(진행 방향) [m]
STOP_SPAN = 0.20         # 정지선 길이(가로) [m]
BLACK = (0.02, 0.02, 0.02)
RED = (0.9, 0.05, 0.05)


def add_box(stage, path, center, heading_deg, length, width, thick, color):
    """바닥에 놓인 납작한 직육면체. length = 진행 방향, width = 가로."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cube)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(center[0], center[1], thick / 2.0))
    xf.AddRotateZOp().Set(heading_deg)
    xf.AddScaleOp().Set(Gf.Vec3f(length, width, thick))
    return cube


def build_track(stage):
    if stage.GetPrimAtPath(TRACK_PATH):
        stage.RemovePrim(TRACK_PATH)
    UsdGeom.Xform.Define(stage, TRACK_PATH)
    UsdGeom.Xform.Define(stage, TRACK_PATH + "/line")

    # 1) 첫 직선: (START_X, 0) → (STRAIGHT1_END_X, 0), 방향 0°
    L1 = STRAIGHT1_END_X - START_X
    add_box(stage, TRACK_PATH + "/line/straight1",
            ((START_X + STRAIGHT1_END_X) / 2, 0.0), 0.0,
            L1, LINE_WIDTH, LINE_THICK, BLACK)

    # 2) 곡선: 중심 (STRAIGHT1_END_X, R), 각도 -90° → -90°+ARC_DEG
    cx, cy = STRAIGHT1_END_X, ARC_RADIUS
    dth = math.radians(ARC_DEG) / ARC_SEGMENTS
    chord = 2 * ARC_RADIUS * math.sin(dth / 2)
    for i in range(ARC_SEGMENTS):
        mid = -math.pi / 2 + (i + 0.5) * dth          # 조각 가운데의 원 위 각도
        px = cx + ARC_RADIUS * math.cos(mid)
        py = cy + ARC_RADIUS * math.sin(mid)
        heading = math.degrees(mid + math.pi / 2)      # 접선 방향
        add_box(stage, f"{TRACK_PATH}/line/arc_{i:02d}", (px, py), heading,
                chord + LINE_WIDTH * 0.5, LINE_WIDTH, LINE_THICK, BLACK)  # 틈 안 생기게 살짝 겹침

    # 3) 곡선 끝점과 방향
    end_ang = -math.pi / 2 + math.radians(ARC_DEG)
    ex = cx + ARC_RADIUS * math.cos(end_ang)
    ey = cy + ARC_RADIUS * math.sin(end_ang)
    hd = end_ang + math.pi / 2                         # 진행 방향 [rad]
    ux, uy = math.cos(hd), math.sin(hd)
    add_box(stage, TRACK_PATH + "/line/straight2",
            (ex + ux * STRAIGHT2_LEN / 2, ey + uy * STRAIGHT2_LEN / 2), math.degrees(hd),
            STRAIGHT2_LEN, LINE_WIDTH, LINE_THICK, BLACK)

    # 4) 빨간 정지선: 라인을 가로지름, 검은 라인보다 살짝 높게 (겹침 깜빡임 방지)
    sx, sy = ex + ux * STOP_DIST, ey + uy * STOP_DIST
    add_box(stage, TRACK_PATH + "/stop_line", (sx, sy), math.degrees(hd),
            STOP_DEPTH, STOP_SPAN, LINE_THICK * 1.5, RED)

    print(f"[track] 곡선 끝 ({ex:.3f}, {ey:.3f}), 방향 {math.degrees(hd):.1f}°")
    print(f"[track] 정지선 중심 ({sx:.3f}, {sy:.3f})")
    return (ex, ey, hd), (sx, sy)


try:
    import omni.usd  # Isaac Sim 안에서 실행할 때
    build_track(omni.usd.get_context().get_stage())
except ImportError:
    pass  # Isaac Sim 밖(테스트)에서는 build_track(stage)를 직접 호출
