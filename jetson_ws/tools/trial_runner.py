"""Ask for all 20 cells one by one and record what every sensor and method reported.

Started by scripts/trial.sh. Prints one JSON line per state for trial_window.py.
"""
import rclpy,time,json,os,sys
from std_msgs.msg import String
from light_curtain.msg import CurtainStatus,ShelfHands
from hand_detect.msg import Inspection
from pick_fusion.msg import PickDecision
from rclpy.qos import qos_profile_sensor_data as q
rclpy.init(); n=rclpy.create_node('trial_runner'); f=open(os.path.join(sys.argv[1],time.strftime('raw_%Y%m%d_%H%M%S.jsonl')),'w')
st=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
now=lambda:n.get_clock().now().nanoseconds*1e-9
S={'dec':None,'busy':None,'health':{}}; last={}
def w(k,*a): f.write(json.dumps([k,round(now(),4),*a])+'\n'); f.flush()
def cur(k,m):
    b=[x.index for x in m.beams if x.blocked]; S['health'][k]=time.time()
    if last.get(k)!=b: last[k]=b; w(k,st(m),b)
def hands(m):
    p=bool(m.hands or m.candidates or m.multiple_hands); S['health']['map']=time.time() if m.valid else 0
    if p: S['busy']=time.time()
    k=[[h.row,h.col] for h in m.hands]+[m.multiple_hands,m.detail]
    if last.get('m')!=k: last['m']=k; w('map',st(m),k)
def cam(m):
    if m.status=='UNKNOWN': return
    S['health']['cam']=time.time(); w('cam',st(m),m.pipeline_age_ms,[[round(v,4) for v in (h.x,h.y,h.confidence)] for h in m.hands])
def dec(m):
    S['dec']=m; w('dec',m.request_id,m.target,m.done,m.curtain_cell,[[x.method,x.state,round(x.time_s,3),x.reason] for x in m.methods],[round(v,4) for v in (m.box_x,m.box_y,m.box_distance)])
n.create_subscription(CurtainStatus,'/gl_r/status',lambda m:cur('glr',m),q); n.create_subscription(CurtainStatus,'/gl_v/status',lambda m:cur('glv',m),q)
n.create_subscription(ShelfHands,'/shelf/hands',hands,10); n.create_subscription(Inspection,'/deepstream/detections',cam,q); n.create_subscription(PickDecision,'/fusion/decision',dec,10)
req=n.create_publisher(String,'/fusion/request',10); lab=n.create_publisher(String,'/trial/label',10)
def spin(s,c=lambda:False):
    e=time.time()+s
    while time.time()<e:
        rclpy.spin_once(n,timeout_sec=.05)
        if c(): return True
    return False
def say(a,b='',c='w'): print(json.dumps([a,b,c]),flush=True)
end=time.time()+3600
say('STARTING','waiting for all sensors')
ok=spin(60,lambda:all(time.time()-S['health'].get(k,0)<1 for k in('glr','glv','map','cam')))
if not ok: say('SENSOR MISSING',str({k:round(time.time()-v,1) for k,v in S['health'].items()}),'r'); sys.exit(1)
cells=[f'R{r}C{c}' for r in range(1,6) for c in range(1,5)]; i=0; note='Reach in, hold 2 s, take the hand out'; col='w'; good=0
while i<20 and time.time()<end:
    say('CLEAR',note,col); spin(1.0)
    while time.time()-(S['busy'] or 0)<1 and time.time()<end: spin(.1)
    old=S['dec'].request_id if S['dec'] else 0; req.publish(String(data=cells[i]))
    if not spin(1,lambda:S['dec'] and S['dec'].request_id!=old): continue
    rid=S['dec'].request_id; say(cells[i],note+f'     {i+1}/20',col)
    spin(20,lambda:S['dec'].request_id==rid and S['dec'].done); d=S['dec']
    m={x.method:x for x in d.methods}
    if m['curtain_only'].reason=='no hand entered': note='No hand seen, try again: '+cells[i]; col='w'; continue
    p=m['and_position']; good+=p.state=='CONFIRMED'
    note=f"{cells[i]}: {p.state} "+(p.reason or f'{p.time_s:.1f} s'); col='g' if p.state=='CONFIRMED' else 'r'
    lab.publish(String(data='hand '+cells[i])); i+=1
say('DONE',f'{good} of {i} confirmed   last: {note}','g')
spin(1)
