"""R3 소품 만들기: 빨간 큐브(3 cm) + 적재함 모형 (SO-101 기준 위치에 놓음)

Isaac Sim에서 so101_r3.usd를 연 뒤 Window > Script Editor에 붙여 넣고 Run (Stop 상태에서).
다시 실행하면 /World/r3_props를 지우고 새로 만든다.

- 위치는 SO-101 base_link 기준 (so101_waypoints.json의 cube, cargo_floor와 같은 값)
- 적재함 모형은 Duckiebot 적재함과 같은 치수. R6에서 Duckiebot이 정지선에 멈추면
  적재함이 이 모형과 같은 자리에 오도록 SO-101을 배치한다 (방향: Duckiebot 진행 방향 = SO-101 기준 −y)
- 큐브: 강체 + 충돌 + 질량 20 g + 마찰 재질(정지·운동 마찰 1.0)
- 적재함 모형: 충돌만 (움직이지 않음)
"""
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROBOT = "/World/so101_new_calib"      # SO-101 루트 prim
BASE = ROBOT + "/base_link"
ROOT = "/World/r3_props"

CUBE = (0.05, -0.22, 0.015)            # 큐브 중심 [m], base_link 기준
CUBE_SIZE = 0.03
CUBE_MASS = 0.02                       # [kg]
CARGO = (0.22, 0.0, 0.064)             # 적재함 바닥 윗면 중심 [m], base_link 기준
CARGO_IN_X, CARGO_IN_Y = 0.062, 0.112  # 안쪽 크기 (Duckiebot 적재함: 진행 방향 11.2 cm × 폭 6.2 cm)
WALL_T, WALL_H, FLOOR_T = 0.004, 0.04, 0.004
RED, GRAY = (0.85, 0.05, 0.05), (0.55, 0.55, 0.6)


def box(stage, path, center, size, color, collider=True):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(c)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def build(stage):
    base = stage.GetPrimAtPath(BASE)
    if not base:
        raise RuntimeError(f"{BASE} 가 없습니다. ROBOT 경로를 Stage에 맞게 고치세요.")
    if stage.GetPrimAtPath(ROOT):
        stage.RemovePrim(ROOT)
    # base_link의 월드 위치·방향을 그대로 따라가는 Xform 아래에 만든다
    m = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    root = UsdGeom.Xform.Define(stage, ROOT)
    root.AddTransformOp().Set(Gf.Matrix4d(m.RemoveScaleShear()))

    # 마찰 재질
    mat = UsdShade.Material.Define(stage, ROOT + "/grip_material")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(1.0)
    pm.CreateDynamicFrictionAttr(1.0)
    pm.CreateRestitutionAttr(0.0)

    # 큐브
    cube = box(stage, ROOT + "/cube", CUBE, (CUBE_SIZE,) * 3, RED)
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(CUBE_MASS)
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
        mat, UsdShade.Tokens.weakerThanDescendants, "physics")

    # 적재함 모형 (받침 + 벽 4개)
    cx, cy, cz = CARGO
    UsdGeom.Xform.Define(stage, ROOT + "/cargo")
    box(stage, ROOT + "/cargo/stand", (cx, cy, cz / 2), (CARGO_IN_X + 2 * WALL_T, CARGO_IN_Y + 2 * WALL_T, cz), GRAY)
    zc = cz + WALL_H / 2
    ox, oy = CARGO_IN_X / 2 + WALL_T / 2, CARGO_IN_Y / 2 + WALL_T / 2
    box(stage, ROOT + "/cargo/wall_xp", (cx + ox, cy, zc), (WALL_T, CARGO_IN_Y + 2 * WALL_T, WALL_H), GRAY)
    box(stage, ROOT + "/cargo/wall_xn", (cx - ox, cy, zc), (WALL_T, CARGO_IN_Y + 2 * WALL_T, WALL_H), GRAY)
    box(stage, ROOT + "/cargo/wall_yp", (cx, cy + oy, zc), (CARGO_IN_X, WALL_T, WALL_H), GRAY)
    box(stage, ROOT + "/cargo/wall_yn", (cx, cy - oy, zc), (CARGO_IN_X, WALL_T, WALL_H), GRAY)

    print("[r3] base_link 월드 위치", m.ExtractTranslation())
    print("[r3] 큐브", CUBE, "적재함 바닥", CARGO, "(base_link 기준)")


try:
    import omni.usd
    build(omni.usd.get_context().get_stage())
except ImportError:
    pass
