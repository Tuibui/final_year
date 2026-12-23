"""Offline: fit the real camera to rack landmarks and write each cell's zone in the image.

Usage: python3 camera_zones.py cell_zones.yaml [frame.png overlay.png]
If the camera moves, re-pick the pixel landmarks below on a new 1280x720 frame.
World metres from the rack CAD: x right, y into the shelf, z up.
"""
import itertools
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
C=np.array([640,360.]); AX=np.diag([1.,-1.,-1.])
B={1.0985:[(130,101),(200,84.5),(300,67),(380,62),(500,53),(620,53.5),(740,55.5),(840,62),(960,77),(1067,96)],
 .8795:[(210,153),(300,144),(400,137),(500,132.5),(600,132),(700,133),(800,137),(900,142),(1010,152.5)],
 .6605:[(280,189),(350,184),(430,181),(500,179),(600,179),(700,181),(800,184),(950,192.5)],
 .4415:[(320,218),(400,214.5),(500,212.5),(600,212),(700,213),(800,216),(910,220)]}
X=[-.3205,-.1105,.0985,.3075]
BOT=[(443,280),(552,280),(660,281),(766,283)]; TOP=[(153,81),(418,42),(772,40),(1050,77)]
def proj(P,p):
    q=R.from_euler('xyz',p[:3],degrees=True).apply((np.asarray(P,float)-p[3:6])@AX)
    r=np.hypot(q[:,0],q[:,1]); t=np.arctan2(r,q[:,2]); d=t*(1+p[7]*t*t)
    return C+q[:,:2]*(p[6]*d/np.maximum(r,1e-9))[:,None]
def res(p,skip=None):
    e=[]
    for z,o in B.items():
        if z==skip: continue
        x=np.linspace(-.54,.54,150); u,v=proj(np.c_[x,x*0+.0685,x*0+z],p).T; o=np.array(o); e+=list(np.interp(o[:,0],u,v)-o[:,1])
    for x,b,t in zip(X,BOT,TOP):
        if x==skip: continue
        e+=list((proj([[x,-.002,.24]],p)[0]-[b[0],b[1]-2]))
        z=np.linspace(1.0,1.31,60); u,v=proj(np.c_[z*0+x,z*0-.002,z],p).T
        k=np.argsort(v); e.append(np.interp(t[1],v[k],u[k])-t[0])
    return np.array(e)
p0=[-2,0,0,0,-.21,1.68,620,-.01]
def fit(skip=None): return least_squares(res,p0,args=(skip,),x_scale=[1,1,1,.05,.05,.05,50,.05],loss='soft_l1',f_scale=3).x
XS=[(-.52,-.33),(-.311,-.12),(-.101,.089),(.108,.298)]
ZS=[(1.108,1.29),(.889,1.089),(.67,.87),(.451,.651),(.25,.432)]
DEPTH=(-.10,.08)   # hand centre from just in front of the curtain to just inside

def zones(p):
    out={}
    for r,z in enumerate(ZS,1):
        for c,x in enumerate(XS,1):
            out[f'R{r}C{c}']=cv2.convexHull(proj(list(itertools.product(x,DEPTH,z)),p).astype(np.float32))[:,0]
    return out

if __name__=='__main__':
    p=fit(); e=abs(res(p)); print('lens',p[3:6].round(3),'error px mean',e.mean().round(1),'max',e.max().round(1))
    Z=zones(p)
    with open(sys.argv[1],'w') as f:
        f.write("""# Zone of each cell in the camera image: where the centre of the hand box may be
# while a hand is entering that cell. Corners x, y as fractions of the image.
# Written by tools/camera_zones.py from one real frame (2026-12-23) and the rack CAD.
# If the camera moves, run it again. Set zones_checked after testing with a real hand.
/**:
  ros__parameters:
    zones_checked: false
    rows: 5
    cols: 4
    zones:
""")
        for k,h in Z.items(): f.write(f"      {k}: ["+', '.join(f'{v:.3f}' for v in (h/[1280,720]).ravel())+']\n')
    if len(sys.argv)>3:
        im=cv2.imread(sys.argv[2])
        for i,(k,h) in enumerate(Z.items()):
            col=[(60,60,255),(0,200,255),(60,220,60),(255,180,0),(255,60,220)][i//4]
            cv2.polylines(im,[h.astype(int)],True,col,2); m=h.mean(0).astype(int)
            cv2.putText(im,k,(int(m[0])-15,int(m[1])),0,.45,(0,0,0),3); cv2.putText(im,k,(int(m[0])-15,int(m[1])),0,.45,col,1)
        cv2.imwrite(sys.argv[3],im)
