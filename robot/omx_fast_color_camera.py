#!/usr/bin/env python3
"""Live circle lock -> container predicted PREGRASP test. P commits one attempt.
Default: request save only. --run: P closes camera then commands arm11..15.
ID16 closes ONCE. Confirm stopped table, then lift/carry to RED bin HOLD. No release.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import uuid
import numpy as np
import omx_predict_preview as preview

def run_robot(container,destination,robot_script='omx_fast_color_robot.py',flag='--request'):
    command='export PYTHONPATH="/tmp/omx_check_sdk:${PYTHONPATH:-}"; exec python3 -u /tmp/'+robot_script+' '+flag+' '+destination+' --run --watch-host'
    process=subprocess.Popen(['docker','exec','-u','0','-i',container,'bash','-lc',command],stdin=subprocess.PIPE,text=True)
    cancelled=False
    try:
        while process.poll() is None:
            try:process.stdin.write('PING\n');process.stdin.flush()
            except BrokenPipeError:break
            time.sleep(.2)
    except KeyboardInterrupt:
        cancelled=True
        print('STOP requested; waiting for robot exit.',flush=True)
    finally:
        try:
            if cancelled and process.poll() is None:process.stdin.write('STOP\n');process.stdin.flush()
        except (BrokenPipeError,OSError):pass
        finally:
            try:process.stdin.close()
            except (BrokenPipeError,OSError):pass
        try:code=process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            kill_script="import os,signal,sys;from pathlib import Path\nfor p in Path('/proc').glob('[0-9]*/cmdline'):\n try:\n  a=p.read_bytes().split(bytes([0]))\n  if sys.argv[1].encode() in a and sys.argv[2].encode() in a:os.kill(int(p.parent.name),signal.SIGINT)\n except (OSError,ValueError):pass"
            subprocess.run(['docker','exec',container,'python3','-c',kill_script,'/tmp/'+robot_script,destination],check=True,timeout=3)
            try:code=process.wait(timeout=3)
            except subprocess.TimeoutExpired:raise RuntimeError('Robot exit NOT confirmed; stop table and inspect robot. Do not restart.')
    if cancelled:raise KeyboardInterrupt
    if code:raise RuntimeError('Robot stopped with exit code '+str(code)+'; inspect abort log')

def circle_model(tracker):
    history=tracker.circle_history
    t=history[-1][0]
    times=np.array([a-t for a,b in history]);points=np.array([b for a,b in history])
    A=np.column_stack((2*points,np.ones(len(points))))
    coefficients,_,rank,_=np.linalg.lstsq(A,np.sum(points**2,axis=1),rcond=None)
    if rank<3:raise ValueError('Circle fit is degenerate')
    center=coefficients[:2];radii=np.linalg.norm(points-center,axis=1)
    angles=np.unwrap(np.arctan2(points[:,1]-center[1],points[:,0]-center[0]))
    mask=times>=-5
    omega,phase=np.polyfit(times[mask],angles[mask],1)
    return dict(reference_s=t,center_mm=center.tolist(),radius_mm=float(radii.mean()),
                omega_rad_s=float(omega),phase_rad=float(phase),radial_std_mm=float(radii.std()))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true')
    p.add_argument('--color',choices=['red','blue','green'],default='red')
    p.add_argument('--backend',choices=['gst','v4l2'],default='gst')
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('omx_rgb_hsv.json'))
    p.add_argument('--container',default='open_manipulator')
    args=p.parse_args()
    import cv2
    import omx_rgb_disk100 as detector
    saved=json.loads(args.config.read_text());settings=saved['colors'];minimum=int(saved.get('min_area',100))
    tracker=preview.CircleTracker(horizon=10.98)
    # This preview does not use the base scorer's fifth-method dictionary.
    tracker.sums['circle']=[0.,0]
    h=detector.table_homography();inverse=np.linalg.inv(h)
    cap=detector.open_camera(argparse.Namespace(backend=args.backend,device='/dev/video0'))
    request=None
    armed_until=None
    next_attempt=0.
    print('Arm must remain at OBSERVATION; empty fingers OPEN; Wizard disconnected.',flush=True)
    print('Selected color / destination:',args.color,'->',args.color,'bin',flush=True)
    print('P: ONE full cycle: selected color -> matching bin -> observation' if args.run else 'P: save model only (NO motion)',flush=True)
    print('Track one selected-color block ~40s. Q cancels. ID16 CLOSES ONCE with --run. Contact -> immediate lift/carry/release/return; one cycle, no Enter.',flush=True)
    try:
        while True:
            ok,frame=cap.read();t=time.monotonic()
            if not ok or frame is None:raise ValueError('Camera read failed')
            if frame.shape[:2]!=(480,640):raise ValueError('Expected640x480 calibration frame')
            objects,_=detector.detect(frame,settings,minimum)
            selected=[o for o in objects if o['color']==args.color]
            pred={};xy=None
            if len(selected)==1:
                o=selected[0];xy=detector.table_position(o['u'],o['v'],h)
                if xy is not None:pred,_=tracker.update(t,xy)
                else:tracker.reset()
            else:tracker.reset()
            ready='circle' in pred
            output=frame.copy()
            polygon=[]
            import omx_workspace_pregrasp as workspace
            for coord,raw in workspace.SAMPLES[1:7]:
                uv=inverse@np.r_[coord,1.]
                polygon.append(np.rint(uv[:2]/uv[2]).astype(int))
            cv2.polylines(output,[np.array(polygon,dtype=np.int32)],True,(170,170,170),1)
            if xy is not None:
                cv2.drawMarker(output,(round(o['u']),round(o['v'])),(0,0,255),cv2.MARKER_CROSS,18,2)
            if ready:
                uv=inverse@np.r_[pred['circle'],1.]
                if abs(uv[2])>1e-9:
                    u,v=uv[:2]/uv[2]
                    if 0<=u<640 and 0<=v<480:cv2.drawMarker(output,(round(u),round(v)),(0,200,0),cv2.MARKER_CROSS,22,2)
            elapsed=0 if not tracker.circle_history else t-tracker.circle_history[0][0]
            if armed_until is not None:
                if time.monotonic()>=armed_until:
                    print('Waiting expired after40s. No motion; press P to arm again.',flush=True)
                    armed_until=None
                label='ARMED FAST COLOR CYCLE: wait phase; Q cancels' if armed_until is not None else 'Wait expired; P to retry'
            else:
                label=('MODEL READY: P = ARM FAST COLOR CYCLE' if args.run else 'MODEL READY: P = SAVE WHEN REACHABLE') if ready else f'Warming up {elapsed:.1f}/40s; one {args.color} block'
            cv2.rectangle(output,(0,0),(640,60),(245,245,245),-1)
            cv2.putText(output,label,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,90,0) if ready else (0,0,0),1)
            cv2.putText(output,'Green: 10.98s preview. Final time/XY recalculated at P.',(8,45),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),1)
            cv2.imshow('OMX FAST COLOR CYCLE',output)
            key=cv2.waitKey(1)&255
            if key in (27,ord('q')):return
            if key==ord('p'):
                if not ready:print('Not ready yet; keep tracking.',flush=True);continue
                armed_until=time.monotonic()+40.
                next_attempt=0.
                print('Armed40s: auto-move then ID16 CLOSE ONCE. Q cancels.',flush=True)
            if armed_until is not None and ready and time.monotonic()>=next_attempt:
                next_attempt=time.monotonic()+.5
                request=dict(circle_model=circle_model(tracker),color=args.color,
                             mode='TIMED_ONE_SHOT_CLOSE',closing_delay_s=.86)
                # Refuse unreachable phases while keeping camera/tracker alive.
                import omx_fast_color_robot as planner
                c=planner.local.configure_bounds(planner.arm.load_control())
                try:
                    planned=planner.solve_plan(c,request['circle_model'],c['POSES']['observe'],
                                              time.monotonic(),{i:35 for i in c['ARM']})
                except ValueError as e:
                    request=None
                    continue
                print('Preview target XY:',planned['xy_mm'],flush=True)
                break
    finally:cap.release();cv2.destroyAllWindows()
    path=Path(__file__).parent/('omx_intercept_request_'+uuid.uuid4().hex+'.json')
    path.write_text(json.dumps(request,indent=2))
    print('Saved request:',path,flush=True)
    if not args.run:print('SAVE ONLY. No robot commands.');return
    destination='/tmp/'+path.name
    subprocess.run(['docker','cp',str(path),args.container+':'+destination],check=True)
    run_robot(args.container,destination)

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('Stopped.')
    except Exception as e:raise SystemExit('ERROR: '+str(e))
