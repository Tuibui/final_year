"""Large on-screen target and result for trial_runner.py (JSON lines on stdin). q closes it."""
import cv2,numpy as np,json,sys,threading,time
s=['STARTING','','w']; done=[0]
def rd():
    for l in sys.stdin:
        try: s[:]=json.loads(l)
        except Exception: pass
    done[0]=time.time()
threading.Thread(target=rd,daemon=True).start(); C={'w':(230,230,230),'g':(90,220,90),'r':(80,80,255)}
cv2.namedWindow('Pick trial',cv2.WINDOW_NORMAL); cv2.resizeWindow('Pick trial',900,525); cv2.moveWindow('Pick trial',700,60)
while not done[0] or time.time()-done[0]<600:
    im=np.zeros((700,1200,3),np.uint8); t=s[0]; k=14 if len(t)<5 else 4
    if t=='CLEAR': t='HAND OUT'
    (a,b),_=cv2.getTextSize(t,0,k,k*3); cv2.putText(im,t,((1200-a)//2,300+b//2),0,k,(0,220,255) if len(s[0])<5 else (160,160,160),k*3,cv2.LINE_AA)
    (a,b),_=cv2.getTextSize(s[1],0,1.1,2); z=1.1*min(1,1140/max(a,1)); (a,b),_=cv2.getTextSize(s[1],0,z,2); cv2.putText(im,s[1],((1200-a)//2,620),0,z,C[s[2]],2,cv2.LINE_AA)
    cv2.imshow('Pick trial',im)
    if cv2.waitKey(100)==ord('q'): break
