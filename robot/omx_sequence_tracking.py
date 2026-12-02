"""Pure observation helpers for red/blue/green sequential pick cycles."""
from collections import deque
import math
import numpy as np

ORDER=('red','blue','green')

def checked_model(model):
    values=[model['reference_s'],model['phase_rad'],model['omega_rad_s'],model['radius_mm'],*model['center_mm']]
    if not all(math.isfinite(v) for v in values):raise ValueError('Non-finite circle model')
    if len(model['center_mm'])!=2 or not 5<=model['radius_mm']<=100:raise ValueError('Unsupported circle geometry')
    if not .01<=abs(model['omega_rad_s'])<=1 or model.get('radial_std_mm',0)>3:raise ValueError('Unstable circle speed/fit')
    return model

class Reacquire:
    """Reuse initial geometry, but estimate fresh phase/speed from post-return images."""
    def __init__(self,geometry,window=5.):
        self.geometry=checked_model(dict(geometry));self.window=window;self.history=deque();self.reason='Warming up'
    def update(self,t,points):
        if len(points)!=1:
            self.history.clear();self.reason='Need exactly one target color';return None
        point=np.asarray(points[0],dtype=float)
        radial=float(np.linalg.norm(point-np.asarray(self.geometry['center_mm'])))
        if not np.isfinite(radial) or abs(radial-self.geometry['radius_mm'])>5:
            self.history.clear();self.reason='Geometry shifted; stop and check layout';return None
        self.history.append((t,point))
        while self.history and t-self.history[0][0]>self.window:self.history.popleft()
        if len(self.history)<20 or t-self.history[0][0]<self.window-.2:
            self.reason='Warming up';return None
        ts=np.asarray([a-t for a,b in self.history]);xy=np.asarray([b for a,b in self.history])
        center=np.asarray(self.geometry['center_mm']);radii=np.linalg.norm(xy-center,axis=1)
        angle=np.unwrap(np.arctan2(xy[:,1]-center[1],xy[:,0]-center[0]))
        omega,phase=np.polyfit(ts,angle,1)
        residual=float(np.sqrt(np.mean((angle-(omega*ts+phase))**2))*self.geometry['radius_mm'])
        if omega*self.geometry['omega_rad_s']<=0 or not .75<=abs(omega/self.geometry['omega_rad_s'])<=1.25:
            self.reason='Rotation speed/direction changed';return None
        if residual>3 or abs(float(radii.mean())-self.geometry['radius_mm'])>3:
            self.reason='Unstable observation fit';return None
        model=dict(self.geometry,reference_s=t,phase_rad=float(phase),omega_rad_s=float(omega),
                   radial_std_mm=float(radii.std()),reacquisition_s=float(ts[-1]-ts[0]),angular_fit_rmse_mm=residual)
        self.reason='Ready';return checked_model(model)

class RemovalGuard:
    def __init__(self,seconds=.8):self.seconds=seconds;self.absent_since=None
    def update(self,t,points):
        if points:self.absent_since=None;return False
        if self.absent_since is None:self.absent_since=t
        return t-self.absent_since>=self.seconds

def verify_completion(receipt,sequence_id,request_id,color):
    if not isinstance(receipt,dict) or receipt.get('status')!='CYCLE_COMPLETE':raise ValueError('Robot completion not confirmed; sequence stopped')
    for key,value in [('sequence_id',sequence_id),('request_id',request_id),('color',color)]:
        if receipt.get(key)!=value:raise ValueError('Completion receipt mismatch: '+key)
    return True
