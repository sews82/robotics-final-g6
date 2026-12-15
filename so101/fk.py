"""SO-101 순기구학: 팀원 USD(physics layer)의 관절 기준 좌표(localPos0/localRot0)로 계산"""
import numpy as np
from pxr import Sdf, Gf
import os
LAY = Sdf.Layer.FindOrOpen(os.environ.get("SO101_PHYSICS_USD", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "isaac_sim", "scenes", "so101_new_calib", "configuration", "so101_new_calib_physics.usd")))
ORDER = ["shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll","gripper"]
def T(pos, quat):  # quat USD (real, i, j, k)
    q = Gf.Quatd(quat.GetReal(), Gf.Vec3d(quat.GetImaginary()))
    R = np.array(Gf.Matrix4d().SetRotate(q).ExtractRotationMatrix()).T  # Gf는 행벡터 규약 → 전치
    M = np.eye(4); M[:3,:3] = R; M[:3,3] = list(pos); return M
def Rz(deg):
    c,s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); M=np.eye(4); M[:2,:2]=[[c,-s],[s,c]]; return M
J = {}
for name in ORDER + ["gripper_frame_joint"]:
    sp = LAY.GetPrimAtPath(f"/so101_new_calib/joints/{name}")
    g = lambda a: sp.attributes[a].default
    assert tuple(g("physics:localPos1")) == (0,0,0)
    J[name] = (T(g("physics:localPos0"), g("physics:localRot0")), T(g("physics:localPos1"), g("physics:localRot1")))
def fk(q_deg, upto="gripper_frame"):
    """q_deg: 관절 5개(pan..wrist_roll) [deg]. 반환: base_link 기준 링크 4x4 목록"""
    M = np.eye(4); out = {"base_link": M.copy()}
    names = ["shoulder_link","upper_arm_link","lower_arm_link","wrist_link","gripper_link"]
    for jn, ln, q in zip(ORDER[:5], names, q_deg):
        A, B = J[jn]; M = M @ A @ Rz(q) @ np.linalg.inv(B); out[ln] = M.copy()
    A, B = J["gripper_frame_joint"]; out["gripper_frame"] = M @ A @ np.linalg.inv(B)
    return out
if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    f = fk([0,0,0,0,0])
    for k,v in f.items(): print(f"{k:15s} pos {v[:3,3]}  z축 {v[:3,2]}  x축 {v[:3,0]}")
    for pan in (0, 45, 90):
        print("pan", pan, "→ tool", fk([pan,0,0,0,0])["gripper_frame"][:3,3])
