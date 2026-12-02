#!/usr/bin/env python3
"""Camera-only future XY prediction preview; NO SDK/serial/motor commands.
Requires omx_rgb_disk100.py and existing omx_rgb_hsv.json beside this file.
Compare hold, XY linear regression, alpha-beta, and XY constant-velocity KF.
Parameters are preview defaults, not the MATLAB study's reproduced tuning.
Error uses later camera observations as reference, not independent ground truth.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import time
import uuid
import numpy as np

METHODS = ('hold','regression','alpha_beta','kalman')

class Tracker:
    def __init__(self,horizon=.5,window=1.5,alpha=.65,beta=.12,
                 sigma_mm=2.,accel_noise=100.,max_gap=.5):
        self.horizon=horizon;self.window=window;self.alpha=alpha;self.beta=beta
        self.sigma=sigma_mm;self.accel_noise=accel_noise;self.max_gap=max_gap
        self.generation=0;self.last=None;self.history=deque();self.pending=deque()
        self.sums={m:[0.,0] for m in METHODS}
        self.ab=None;self.vel=None;self.state=None;self.P=None

    def reset(self):
        self.generation+=1;self.last=None;self.history.clear();self.pending.clear()
        self.ab=None;self.vel=None;self.state=None;self.P=None

    def update(self,t,xy):
        z=np.asarray(xy,dtype=float)
        if not np.isfinite(z).all() or not math.isfinite(t):raise ValueError('Non-finite observation')
        if self.last is not None:
            dt=t-self.last[0]
            if dt<=0:raise ValueError('Observation timestamps must increase')
            if dt>self.max_gap:self.reset()
        scores=[]
        if self.last is None:
            self.ab=z.copy();self.vel=np.zeros(2)
            self.state=np.r_[z,[0.,0.]]
            self.P=np.diag([self.sigma**2]*2+[400.]*2)
        else:
            dt=t-self.last[0]
            # Score each prediction ONCE, at its intended future time.
            # Interpolate only over a short, uninterrupted observation gap.
            while self.pending and self.pending[0]['target_s']<=t:
                row=self.pending.popleft();target=row['target_s']
                if self.last[0]<=target and dt<=.25:
                    f=(target-self.last[0])/dt
                    observed=self.last[1]+f*(z-self.last[1])
                    for method,pred in row['predictions'].items():
                        e=float(np.linalg.norm(np.asarray(pred)-observed))
                        self.sums[method][0]+=e*e;self.sums[method][1]+=1
                        scores.append(dict(event='prediction_score',generation=self.generation,
                            method=method,source_s=row['source_s'],target_s=target,
                            predicted_xy_mm=pred,reference_xy_mm=observed.tolist(),error_mm=e,
                            reference='interpolated later camera observation'))
            residual=z-(self.ab+self.vel*dt)
            self.ab=self.ab+self.vel*dt+self.alpha*residual
            self.vel=self.vel+(self.beta/dt)*residual
            F=np.eye(4);F[0,2]=dt;F[1,3]=dt
            G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]])
            Q=self.accel_noise**2*(G@G.T)
            self.state=F@self.state;self.P=F@self.P@F.T+Q
            H=np.array([[1.,0,0,0],[0,1.,0,0]])
            R=np.eye(2)*self.sigma**2
            K=np.linalg.solve(H@self.P@H.T+R,H@self.P).T
            self.state=self.state+K@(z-H@self.state)
            A=np.eye(4)-K@H
            self.P=A@self.P@A.T+K@R@K.T
        self.history.append((t,z.copy()))
        while self.history and t-self.history[0][0]>self.window:self.history.popleft()
        self.last=(t,z.copy())
        # Warmup shared across methods; short histories do not produce scores.
        if len(self.history)<5 or t-self.history[0][0]<.3:return {},scores
        ts=np.array([a-t for a,b in self.history]);zs=np.array([b for a,b in self.history])
        coeff=np.linalg.lstsq(np.column_stack((np.ones(len(ts)),ts)),zs,rcond=None)[0]
        h=self.horizon
        predictions={
            'hold':z.tolist(),
            'regression':(coeff[0]+h*coeff[1]).tolist(),
            'alpha_beta':(self.ab+h*self.vel).tolist(),
            'kalman':(self.state[:2]+h*self.state[2:]).tolist()}
        self.pending.append(dict(source_s=t,target_s=t+h,predictions=predictions))
        return predictions,scores

    def rmse(self):
        return {m:(math.sqrt(s/n) if n else None) for m,(s,n) in self.sums.items()}

class CircleTracker(Tracker):
    """Geometry from past40s, angular velocity from past5s; no future data."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.circle_history=deque()

    def reset(self):
        super().reset()
        if hasattr(self,'circle_history'):self.circle_history.clear()

    def update(self,t,xy):
        pred,scores=super().update(t,xy)
        self.circle_history.append((t,np.asarray(xy,dtype=float)))
        while self.circle_history and t-self.circle_history[0][0]>40:
            self.circle_history.popleft()
        if not pred or t-self.circle_history[0][0]<39.5:return pred,scores
        ts=np.array([a-t for a,b in self.circle_history])
        pts=np.array([b for a,b in self.circle_history])
        A=np.column_stack((2*pts,np.ones(len(pts))))
        coefficients,_,rank,_=np.linalg.lstsq(A,np.sum(pts**2,axis=1),rcond=None)
        if rank<3:return pred,scores
        center=coefficients[:2]
        radii=np.linalg.norm(pts-center,axis=1)
        radius=float(np.mean(radii))
        if not 5<=radius<=100 or np.std(radii)>3:return pred,scores
        angles=np.unwrap(np.arctan2(pts[:,1]-center[1],pts[:,0]-center[0]))
        if np.ptp(angles)<np.pi:return pred,scores
        mask=ts>=-5
        if np.count_nonzero(mask)<5:return pred,scores
        slope,intercept=np.polyfit(ts[mask],angles[mask],1)
        angle=intercept+slope*self.horizon
        pred['circle']=(center+radius*np.array([np.cos(angle),np.sin(angle)])).tolist()
        # Tracker.pending holds this same predictions dictionary; scored later.
        return pred,scores

def self_test():
    tracker=Tracker()
    for n in range(180):
        t=n/15.;pred,scores=tracker.update(t,(10+2*t,-5+3*t))
    assert np.allclose(pred['regression'],[10+2*(t+.5),-5+3*(t+.5)])
    assert tracker.rmse()['regression']<1e-8
    assert tracker.sums['hold'][1]>100
    assert abs(tracker.rmse()['hold']-math.hypot(2,3)*.5)<1e-8
    old=tracker.generation;tracker.update(t+1,(0,0))
    assert tracker.generation==old+1 and not tracker.pending
    try:tracker.update(t+1,(0,0))
    except ValueError:pass
    else:raise AssertionError('Non-increasing time accepted')
    circle=Tracker()
    for n in range(900):
        t=n/15;pred,scores=circle.update(t,(35*math.cos(.2*t),35*math.sin(.2*t)))
    assert all(math.isfinite(v) for v in circle.rmse().values())
    print('PASS: linear predictions, future-time scoring, gap reset, timestamp rejection, circular sequence')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--color',choices=['red','blue','green'],default='red')
    p.add_argument('--horizon',type=float,default=.5)
    p.add_argument('--window',type=float,default=1.5)
    p.add_argument('--backend',choices=['gst','v4l2'],default='gst')
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('omx_rgb_hsv.json'))
    p.add_argument('--device',default='/dev/video0')
    p.add_argument('--log',type=Path,default=Path(__file__).parent/'omx_prediction_logs'/('preview_'+uuid.uuid4().hex+'.jsonl'))
    p.add_argument('--self-test',action='store_true')
    p.add_argument('--circle',action='store_true',help='Add circular prediction after about40s of tracking')
    args=p.parse_args()
    if args.self_test:self_test();return
    if not (.05<=args.horizon<=30 and .3<=args.window<=5):p.error('horizon .05..30 seconds; window .3..5 seconds')
    import cv2
    import omx_rgb_disk100 as detector
    if not args.config.exists():raise RuntimeError('Existing tuned HSV config missing: '+str(args.config))
    global METHODS
    if args.circle:METHODS=('hold','regression','alpha_beta','kalman','circle')
    tracker=(CircleTracker if args.circle else Tracker)(args.horizon,args.window)
    homography=detector.table_homography();inverse=np.linalg.inv(homography)
    base_detect=detector.detect;base_show=cv2.imshow;base_open=detector.open_camera
    latest={'pred':{},'message':'waiting','xy':None};last_frame=[None];cap_holder=[]
    colors={'hold':(180,180,180),'regression':(255,170,0),
            'alpha_beta':(0,220,255),'kalman':(255,0,255),'circle':(0,160,0)}
    args.log.parent.mkdir(parents=True,exist_ok=True)
    with args.log.open('x',encoding='utf-8',buffering=1) as log:
        def emit(row):log.write(json.dumps(row,ensure_ascii=False)+'\n')
        emit(dict(event='session',color=args.color,horizon_s=args.horizon,window_s=args.window,
                  timestamp_basis='host frame-read completion; NOT sensor exposure time',
                  alpha=.65,beta=.12,sigma_mm=2.,accel_noise=100.,
                  circle_enabled=args.circle,circle_geometry_window_s=40,circle_velocity_window_s=5,
                  calibration='2026-11-18-fixed-view-65mm',motor_commands=False,
                  note='Preview defaults, not validated reproduction of MATLAB parameters.'))
        class Capture:
            def __init__(self,cap):self.cap=cap
            def read(self):
                result=self.cap.read();last_frame[0]=time.monotonic();return result
            def release(self):return self.cap.release()
            def __getattr__(self,name):return getattr(self.cap,name)
        def open_camera(a):
            cap=Capture(base_open(a));cap_holder.append(cap);return cap
        def detect(frame,settings,min_area,roi=None):
            objects,masks=base_detect(frame,settings,min_area,roi)
            t=last_frame[0]
            selected=[o for o in objects if o['color']==args.color]
            latest.update(pred={},xy=None,message='waiting for ONE '+args.color)
            if len(selected)!=1:
                # Do not merge multiple same-color blocks or bridge lost tracks.
                tracker.reset()
                emit(dict(event='missing_or_ambiguous',host_read_done_s=t,count=len(selected)))
                return objects,masks
            o=selected[0];xy=detector.table_position(o['u'],o['v'],homography)
            if xy is None:
                tracker.reset();latest['message']='outside R100';return objects,masks
            pred,scores=tracker.update(t,xy)
            for row in scores:emit(row)
            latest.update(pred=pred,xy=xy,message='tracking' if pred else 'warming up')
            emit(dict(event='observation_prediction',generation=tracker.generation,
                      host_read_done_s=t,uv=[o['u'],o['v']],table_xy_mm=xy.tolist(),
                      target_s=t+args.horizon,predictions=pred,rmse_mm=tracker.rmse()))
            return objects,masks
        def show(name,frame):
            if name=='OMX RGB':
                frame=frame.copy()
                cv2.rectangle(frame,(0,27),(640,142),(245,245,245),-1)
                cv2.putText(frame,f'{args.color} | {latest["message"]} | horizon {args.horizon:.2f}s',
                            (8,44),cv2.FONT_HERSHEY_SIMPLEX,.45,(20,20,20),1)
                for n,method in enumerate(METHODS):
                    pred=latest['pred'].get(method);rmse=tracker.rmse()[method]
                    label=method+(' warming' if pred is None else f' ({pred[0]:+.1f},{pred[1]:+.1f})')
                    label+=' RMSE '+('--' if rmse is None else f'{rmse:.1f}')+'mm'
                    cv2.putText(frame,label,(8,65+18*n),cv2.FONT_HERSHEY_SIMPLEX,.4,colors[method],1)
                    if pred is not None:
                        uv=inverse@np.array([*pred,1.])
                        if np.isfinite(uv).all() and abs(uv[2])>1e-9:
                            u,v=uv[:2]/uv[2]
                            if 0<=u<640 and 0<=v<480:
                                pt=(round(u),round(v))
                                cv2.drawMarker(frame,pt,colors[method],cv2.MARKER_CROSS,20,2)
                                cv2.putText(frame,method,pt,cv2.FONT_HERSHEY_SIMPLEX,.35,colors[method],1)
            return base_show(name,frame)
        detector.open_camera=open_camera;detector.detect=detect;cv2.imshow=show
        argv=sys.argv[:]
        print('Camera prediction preview: motor access NONE. Log:',args.log,flush=True)
        try:
            sys.argv=['omx_rgb_disk100.py','--backend',args.backend,'--device',args.device,
                      '--config',str(args.config),'--table-xy']
            detector.main()
        finally:
            detector.open_camera=base_open;detector.detect=base_detect;cv2.imshow=base_show;sys.argv=argv
            for cap in cap_holder:cap.release()
            emit(dict(event='session_end',rmse_mm=tracker.rmse(),counts={m:n for m,(s,n) in tracker.sums.items()}))
            print('Saved:',args.log,flush=True)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('Preview stopped.')
    except Exception as e:raise SystemExit('ERROR: '+str(e))
