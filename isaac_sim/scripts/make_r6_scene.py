"""R6 통합 장면: Duckiebot 장면(duckiebot.usd)에 SO-101과 빨간 큐브를 추가

Isaac Sim에서 duckiebot.usd를 연 뒤(Stop 상태) Window > Script Editor에 붙여 넣고 Run.
다시 실행하면 /World/so101_new_calib 의 배치와 /World/r6_props 를 새로 만든다.

준비: duckiebot.usd와 같은 폴더에 so101_new_calib/ 폴더(그 안에 so101_new_calib.usd, configuration/)를 둔다.

배치 근거 (R2·R3 시험 실측)
- R2: Duckiebot 정지 시 body 평균 (1.2994, 1.2253) m, 방향 +y → 적재함 안쪽 중심 (1.2994, 1.2003), 바닥 윗면 z 0.064
- R3: 같은 경로점으로 큐브가 놓인 위치 평균 (SO-101 base 기준) (0.227, −0.005)
- SO-101을 180° 돌려 놓으면 base 기준 (x, y) → 월드 (BX − x, BY − y)
  → 큐브가 적재함 중심에 오도록 BX = 1.2994 + 0.227, BY = 1.2003 − 0.005
"""
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

SO101_USD = "./so101_new_calib/so101_new_calib.usd"   # duckiebot.usd 기준 상대 경로
ROBOT = "/World/so101_new_calib"
BASE_XY = (1.2994 + 0.227, 1.2003 - 0.005)            # = (1.5264, 1.1953)
BASE_YAW = 180.0
ROOT = "/World/r6_props"
CUBE = (0.05, -0.22, 0.015)    # SO-101 base_link 기준 (R3와 같음) → 월드 약 (1.476, 1.415)
CUBE_SIZE, CUBE_MASS = 0.03, 0.02
RED = (0.85, 0.05, 0.05)


def build(stage):
    old = stage.GetPrimAtPath("/World/Cube")   # R1 때 적재함 시험용으로 넣은 큐브 (적재함을 차지하므로 끔)
    if old and old.IsActive():
        old.SetActive(False)
        print("[r6] /World/Cube 비활성화 (R1 적재함 시험용 큐브)")
    robot = stage.GetPrimAtPath(ROBOT)
    if not robot:
        robot = stage.DefinePrim(ROBOT, "Xform")
        robot.GetReferences().AddReference(SO101_USD)
    xf = UsdGeom.Xformable(robot)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(BASE_XY[0], BASE_XY[1], 0.0))
    xf.AddRotateZOp().Set(BASE_YAW)

    base = stage.GetPrimAtPath(ROBOT + "/base_link")
    if not base:
        raise RuntimeError(f"{ROBOT}/base_link 이 없습니다. SO101_USD 경로({SO101_USD})와 폴더 위치를 확인하세요.")
    if stage.GetPrimAtPath(ROOT):
        stage.RemovePrim(ROOT)
    m = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    root = UsdGeom.Xform.Define(stage, ROOT)
    root.AddTransformOp().Set(Gf.Matrix4d(m.RemoveScaleShear()))

    mat = UsdShade.Material.Define(stage, ROOT + "/grip_material")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(1.0)
    pm.CreateDynamicFrictionAttr(1.0)
    pm.CreateRestitutionAttr(0.0)

    cube = UsdGeom.Cube.Define(stage, ROOT + "/cube")
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*RED)])
    cxf = UsdGeom.Xformable(cube)
    cxf.AddTranslateOp().Set(Gf.Vec3d(*CUBE))
    cxf.AddScaleOp().Set(Gf.Vec3f(CUBE_SIZE, CUBE_SIZE, CUBE_SIZE))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(CUBE_MASS)
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")

    cw = UsdGeom.Xformable(cube).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    print("[r6] SO-101 base 월드", m.ExtractTranslation(), "방향", BASE_YAW)
    print("[r6] 큐브 월드", tuple(round(v, 3) for v in cw), " / Duckiebot 적재함 예상 중심 (1.299, 1.200)")


try:
    import omni.usd
    build(omni.usd.get_context().get_stage())
except ImportError:
    pass
