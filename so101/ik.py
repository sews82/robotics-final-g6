import numpy as np
from scipy.optimize import least_squares
from fk import fk
LIM = {"shoulder_pan":(-110,110),"shoulder_lift":(-100,100),"elbow_flex":(-96.83,96.83),"wrist_flex":(-93,93),"wrist_roll":(-157.21,162.79)}
lo = np.array([v[0] for v in LIM.values()][:4]); hi = np.array([v[1] for v in LIM.values()][:4])
def ik_down(p, seed=(0,20,20,60), roll=0.0):
    """그리퍼 끝(gripper_frame)을 p에, 그리퍼 축(z)을 수직 아래로. 관절 4개(pan, lift, elbow, wrist_flex) [deg]"""
    def res(q4):
        T = fk(list(q4)+[roll])["gripper_frame"]
        return np.r_[(T[:3,3]-p)*100, (T[:3,2]-[0,0,-1])*3]   # 위치 cm 단위, 방향 가중
    best=None
    for s in [seed,(0,-30,60,60),(0,40,-20,70),(0,0,0,90),(0,60,-60,80)]:
        s=np.clip(np.array(s,float),lo+1,hi-1); s[0]=np.clip(np.degrees(np.arctan2(-p[1],p[0])),lo[0]+1,hi[0]-1)
        r=least_squares(res,s,bounds=(lo,hi))
        if best is None or r.cost<best.cost: best=r
    q=best.x; T=fk(list(q)+[roll])["gripper_frame"]
    return q, np.linalg.norm(T[:3,3]-p), np.degrees(np.arccos(np.clip(-T[2,2],-1,1)))
def roll_align(q4, yaw_target_deg=0.0):
    """그리퍼가 아래를 볼 때, 그리퍼 x축이 월드 yaw_target(+90°배수)와 맞도록 wrist_roll 선택"""
    best=None
    for roll in np.arange(-150,155,0.5):
        T=fk(list(q4)+[roll])["gripper_frame"]; x=T[:3,0]
        yaw=np.degrees(np.arctan2(x[1],x[0])); d=(yaw-yaw_target_deg+45)%90-45
        if best is None or abs(d)<abs(best[1]) - 1e-9 or (abs(abs(d)-abs(best[1]))<1e-9 and abs(roll)<abs(best[0])): best=(roll,d)
    return best
