import sys, math, types, os
sys.path[:0]=[os.path.join(os.path.dirname(os.path.abspath(__file__)),"_stub"),os.path.dirname(os.path.abspath(__file__))]
import rclpy.node as rn, time as _time
from sensor_msgs.msg import JointState
import teleop_convert as tc
calib=tc.load_calib()
# 1) 변환식
q,cl=tc.convert({"shoulder_pan.pos":90,"shoulder_lift.pos":-104.5,"elbow_flex.pos":0,"wrist_flex.pos":-30,"wrist_roll.pos":170,"gripper.pos":50},calib)
assert abs(q[0]-math.pi/2)<1e-9 and q[1]==-1.74533 and abs(q[3]+math.radians(30))<1e-9 and q[4]==2.84121
assert abs(q[5]-(-0.10+0.5*1.70))<1e-9 and cl==["shoulder_lift","wrist_roll"]
print("1 변환식 OK", [round(v,3) for v in q], cl)
# 2) 재생 노드: 가짜 시계
now=[100.0]
import so101_teleop_replay as R
R.time.monotonic=lambda: now[0]
rn.Node.OVR={"csv":""+os.path.join(os.path.dirname(os.path.abspath(__file__)),"r4_data","r4_leader_demo.csv")+"","log_dir":"/tmp","ramp_time":2.0}
n=R.TeleopReplay(); tick=n.timers[0]; pub=n.pubs["/so101/teleop_cmd"]
tick(); assert not pub.msgs, "joint_states 전에는 안 보냄"
js=JointState(); js.name=list(tc.JOINTS); js.position=[0.0]*6; n.subs["/so101/joint_states"](js)
tick(); assert pub.msgs[-1].position==[0.0]*6, "시작은 현재 자세"
now[0]+=1.0; tick(); mid=pub.msgs[-1].position
now[0]+=1.0; tick(); first=pub.msgs[-1].position
exp0,_=tc.convert(tc.read_leader_csv(rn.Node.OVR["csv"])[0][1],calib)
assert max(abs(a-b) for a,b in zip(first,exp0))<1e-9; print("2 준비 이동 OK: 중간", [round(v,2) for v in mid])
# 녹화 10.0초 지점 확인 (선형 보간)
now[0]+=10.0; tick(); rows=tc.read_leader_csv(rn.Node.OVR["csv"])
i=max(k for k,(t,_) in enumerate(rows) if t<=10.0); (ta,sa),(tb,sb)=rows[i],rows[i+1]
qa,_=tc.convert(sa,calib); qb,_=tc.convert(sb,calib); s=(10.0-ta)/(tb-ta)
exp=[x+(y-x)*s for x,y in zip(qa,qb)]
assert max(abs(a-b) for a,b in zip(pub.msgs[-1].position,exp))<1e-9; print("3 시간표 재생 OK (t=10.0 s)")
now[0]+=100; tick(); qe,_=tc.convert(rows[-1][1],calib)
assert pub.msgs[-1].position==[float(v) for v in qe]; print("4 끝나면 마지막 자세 유지 OK")
class Res: pass
n.srvs["/so101_teleop/start"](None,Res()); tick(); assert pub.msgs[-1].position==[0.0]*6; print("5 재시작 서비스 OK")
n.destroy_node()
# 3) mux
rn.Node.OVR={"mode":"teleop"}
import so101_mode_mux as M
m=M.ModeMux(); out=m.pubs["/so101/joint_command"]
w=JointState(); w.position=[1]; t=JointState(); t.position=[2]
m.subs["/so101/waypoint_cmd"](w); m.subs["/so101/teleop_cmd"](t); assert [x.position for x in out.msgs]==[[2]]
m.srvs["/so101_mode/waypoint"](None,Res()); m.subs["/so101/teleop_cmd"](t); m.subs["/so101/waypoint_cmd"](w)
assert [x.position for x in out.msgs]==[[2],[1]]; assert m.mode_pub.msgs[-1].data=="waypoint"
print("6 모드 분리 OK: 선택 안 된 쪽은 버림", m.dropped)
