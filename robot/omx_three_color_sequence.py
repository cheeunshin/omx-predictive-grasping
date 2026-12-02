#!/usr/bin/env python3
"""One P commits red -> blue -> green, then stop. No intermediate input.
Initial simultaneous40s fits; fresh5s phase reacquisition after every arm return.
One block per color, existing tested spacing/layout/radius/speed required.
"""
import argparse,json,subprocess,time,uuid
from pathlib import Path
import numpy as np
import omx_predict_preview as preview
import omx_sequence_overlay as overlay
import omx_fast_color_camera as single
import omx_sequence_robot as planner
from omx_sequence_tracking import ORDER,Reacquire,RemovalGuard,checked_model,verify_completion

class Sequence:
    def __init__(self,args):
        self.args=args;self.id=uuid.uuid4().hex;self.models={};self.completed=[]
        directory=Path(__file__).with_name('omx_sequence_logs');directory.mkdir(exist_ok=True)
        self.log=(directory/('sequence_'+self.id+'.jsonl')).open('a',encoding='utf-8',buffering=1)
        settings=json.loads(args.config.read_text());self.settings=settings['colors'];self.minimum=int(settings.get('min_area',100))
        import omx_rgb_disk100 as detector
        self.detector=detector;self.h=detector.table_homography()
    def event(self,name,**kw):
        row=dict(event=name,host_s=time.monotonic(),sequence_id=self.id,**kw)
        line=json.dumps(row,ensure_ascii=False);self.log.write(line+'\n');print(line,flush=True)
    def open(self):return self.detector.open_camera(argparse.Namespace(backend=self.args.backend,device='/dev/video0'))
    def observe(self,cap):
        ok,frame=cap.read();t=time.monotonic()
        if not ok or frame is None:raise RuntimeError('Camera read failed; sequence stopped')
        if frame.shape[:2]!=(480,640):raise ValueError('Camera calibration requires640x480')
        detections,_=self.detector.detect(frame,self.settings,self.minimum)
        points={color:[] for color in ORDER}
        for o in detections:
            if o['color'] not in points:continue
            xy=self.detector.table_position(o['u'],o['v'],self.h)
            if xy is not None:points[o['color']].append(xy.tolist())
        self.display_points=points
        return t,frame,points
    def show(self,frame,label,detail):
        import cv2
        image=overlay.annotate(frame,self.h,getattr(self,'display_points',{}),getattr(self,'display_predictions',{}),getattr(self,'active_color',None))
        cv2.rectangle(image,(0,0),(640,76),(245,245,245),-1)
        cv2.putText(image,label,(8,24),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,0,0),1)
        cv2.putText(image,detail,(8,48),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),1)
        cv2.putText(image,'dot=NOW  +=FUTURE(+10.98s)  ring=active color  |  preview != final target',(8,68),cv2.FONT_HERSHEY_SIMPLEX,.35,(30,30,30),1)
        cv2.imshow('OMX RED BLUE GREEN SEQUENCE',image)
        key=cv2.waitKey(1)&255
        if key in (27,ord('q')):raise KeyboardInterrupt('Sequence cancelled in camera')
        return key
    def prepare(self,index):
        import cv2
        color=ORDER[index];self.active_color=color;self.display_predictions={}
        first=index==0;cap=self.open();deadline=time.monotonic()+180
        trackers={k:preview.CircleTracker(horizon=10.98) for k in ORDER} if first else {}
        for tracker in trackers.values():tracker.sums['circle']=[0.,0]
        reacquire=None if first else Reacquire(self.models[color])
        removal={k:RemovalGuard() for k in self.completed}
        committed=not first;next_attempt=0.;last_status=0.;armed_until=None
        self.event('observation_started',color=color,initial=first,completed=self.completed)
        try:
            while time.monotonic()<deadline:
                t,frame,points=self.observe(cap);model=None;all_ready=False
                self.display_predictions={}
                if first:
                    ready={}
                    for k in ORDER:
                        if len(points[k])==1:
                            pred,_=trackers[k].update(t,points[k][0]);ready[k]='circle' in pred
                            if ready[k]:self.display_predictions[k]=pred['circle']
                        else:trackers[k].reset();ready[k]=False
                    all_ready=all(ready.values())
                    if all_ready:
                        candidates={k:checked_model(single.circle_model(trackers[k])) for k in ORDER}
                        model=candidates[color]
                    label='All3 ready: P starts red -> blue -> green' if all_ready and not committed else 'Warming up ALL3 colors ~40s'
                    if committed:label='Sequence armed: waiting reachable RED phase'
                else:
                    model=reacquire.update(t,points[color]);all_ready=model is not None
                    label=f'{index+1}/3 AUTO {color}: fresh phase ~5s; '+reacquire.reason
                    if model is not None:self.display_predictions[color]=planner.point(model,t+overlay.PREVIEW_SECONDS)
                removed={k:guard.update(t,points[k]) for k,guard in removal.items()}
                removal_ok=all(removed.values())
                detail=' / '.join(k+':'+str(len(points[k])) for k in ORDER)+' | Q cancels'
                key=self.show(frame,label,detail)
                if first and key==ord('p'):
                    if not all_ready:
                        print('세 색이 모두 준비될 때까지 관측하세요.',flush=True);continue
                    committed=True;armed_until=t+90
                    self.event('sequence_committed',order=ORDER)
                if not first and armed_until is None:armed_until=t+90
                if armed_until is not None and t>armed_until:raise RuntimeError('No valid reachable target within90s; no next motion')
                if t-last_status>5:
                    self.event('tracking_status',color=color,counts={k:len(v) for k,v in points.items()},model_ready=all_ready,previous_removed=removed)
                    last_status=t
                if not (committed and all_ready and removal_ok) or t<next_attempt:continue
                next_attempt=t+.5
                c=planner.local.configure_bounds(planner.arm.load_control())
                try:plan=planner.solve_plan(c,model,c['POSES']['observe'],time.monotonic(),{i:35 for i in c['ARM']})
                except ValueError:continue
                if first:self.models=candidates
                self.models[color]=model
                request_id=uuid.uuid4().hex
                request=dict(circle_model=model,color=color,mode='THREE_COLOR_SEQUENCE',closing_delay_s=.86,
                             sequence_id=self.id,request_id=request_id)
                self.event('target_selected',color=color,preview_xy_mm=plan['xy_mm'],request_id=request_id)
                return request
            raise RuntimeError('Observation timeout; check target counts/layout. No next motion.')
        finally:cap.release();cv2.destroyAllWindows()
    def execute(self,request):
        color=request['color'];path=Path(__file__).with_name('omx_intercept_request_'+request['request_id']+'.json')
        remote='/tmp/'+path.name;receipt=remote+'.complete.json'
        request['completion_path']=receipt;path.write_text(json.dumps(request,indent=2))
        if not self.args.run:
            self.event('save_only',color=color,path=str(path));return False
        subprocess.run(['docker','cp',str(path),self.args.container+':'+remote],check=True)
        self.event('robot_started',color=color,request_id=request['request_id'])
        single.run_robot(self.args.container,remote,robot_script='omx_sequence_robot.py')
        script='from pathlib import Path;import sys;print(Path(sys.argv[1]).read_text())'
        result=subprocess.run(['docker','exec','-u','0',self.args.container,'python3','-c',script,receipt],capture_output=True,text=True,check=True)
        verify_completion(json.loads(result.stdout),self.id,request['request_id'],color)
        self.completed.append(color);self.event('robot_completed',color=color,completed=self.completed)
        return True
    def verify_empty(self):
        import cv2
        self.display_predictions={};self.active_color=None
        cap=self.open();guards={c:RemovalGuard() for c in ORDER};deadline=time.monotonic()+15
        try:
            while time.monotonic()<deadline:
                t,frame,points=self.observe(cap)
                empty={c:guards[c].update(t,points[c]) for c in ORDER}
                self.show(frame,'3 cycles ended: checking turntable empty','Q cancels; inspect actual bin placements')
                if all(empty.values()):self.event('turntable_colors_absent',colors=ORDER);return
            raise RuntimeError('A selected color remains on the disk; do not count all3 as successful')
        finally:cap.release();cv2.destroyAllWindows()
    def run(self):
        self.event('sequence_started',order=ORDER,run=self.args.run,build_id='restored_20261130_v1')
        try:
            for index in range(3):
                request=self.prepare(index)
                if not self.execute(request):return
            self.verify_empty();self.event('sequence_complete',completed=self.completed)
            print('빨강 → 파랑 → 초록 순서 완료. 실제 세 통 투입 여부를 확인하세요.',flush=True)
        except BaseException as exc:
            self.event('sequence_aborted',reason=repr(exc),completed=self.completed);raise
        finally:self.log.close()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true');p.add_argument('--backend',choices=['gst','v4l2'],default='gst')
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('omx_rgb_hsv.json'))
    p.add_argument('--container',default='open_manipulator')
    Sequence(p.parse_args()).run()

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit('순서 시험 중단. 자동 재시도 없음.')
    except Exception as e:raise SystemExit('ERROR: '+str(e))
