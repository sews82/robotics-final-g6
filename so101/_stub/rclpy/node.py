class _T:
    def to_msg(self): return 0
class _C:
    def now(self): return _T()
class _L:
    def info(self,m): print("[log]",m)
class _P:
    def __init__(s,topic): s.topic=topic; s.msgs=[]
    def publish(s,m): s.msgs.append(m)
class Node:
    def __init__(s,name): s._p={}; s.pubs={}; s.subs={}; s.srvs={}; s.timers=[]; s.overrides=getattr(Node,"OVR",{})
    def declare_parameter(s,n,d): s._p[n]=s.overrides.get(n,d)
    def get_parameter(s,n):
        class V: pass
        v=V(); v.value=s._p[n]; return v
    def create_publisher(s,t,topic,q): p=_P(topic); s.pubs[topic]=p; return p
    def create_subscription(s,t,topic,cb,q): s.subs[topic]=cb
    def create_service(s,t,name,cb): s.srvs[name]=cb
    def create_timer(s,p,cb): s.timers.append(cb)
    def get_logger(s): return _L()
    def get_clock(s): return _C()
    def destroy_node(s): pass
