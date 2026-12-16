"""Kinematics of the pinned six-axis Piper URDF, in meters/radians."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

ROOT=Path(__file__).resolve().parents[1]
TCP_OFFSET=np.array([0.,0.,.118576923297])

class PiperKinematics:
    def __init__(self):
        tree=ET.parse(ROOT/'sources/piper_ros/src/piper_description/urdf/piper_description.urdf').getroot()
        self.world_from_base=np.array(json.loads((ROOT/'config/robot_base.json').read_text())['world_from_base'],dtype=float)
        self.origins=[];self.limits=[];self.speed_limits=[]
        for i in range(1,7):
            j=tree.find(f"joint[@name='joint{i}']");o=j.find('origin');m=np.eye(4)
            m[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy').split()))).as_matrix()
            m[:3,3]=list(map(float,o.get('xyz').split()));self.origins.append(m)
            l=j.find('limit');self.limits.append([float(l.get('lower')),float(l.get('upper'))]);self.speed_limits.append(float(l.get('velocity')))
        self.limits=np.array(self.limits);self.speed_limits=np.array(self.speed_limits)

    def fk(self,q):
        m=self.world_from_base.copy()
        for o,a in zip(self.origins,q):
            c,s=np.cos(a),np.sin(a);r=np.eye(4);r[:3,:3]=[[c,-s,0],[s,c,0],[0,0,1]];m=m@o@r
        m[:3,3]+=m[:3,:3]@TCP_OFFSET
        return m

    def ik(self,target,seed):
        def residual(q):
            m=self.fk(q)
            return np.r_[m[:3,3]-target[:3,3],.1*Rotation.from_matrix(target[:3,:3].T@m[:3,:3]).as_rotvec()]
        seed=np.clip(seed,self.limits[:,0]+1e-8,self.limits[:,1]-1e-8)
        sol=least_squares(residual,seed,bounds=(self.limits[:,0]+1e-8,self.limits[:,1]-1e-8),max_nfev=80,xtol=1e-10,gtol=1e-10,ftol=1e-10)
        m=self.fk(sol.x);err=np.linalg.norm(m[:3,3]-target[:3,3]);angle=np.linalg.norm(Rotation.from_matrix(target[:3,:3].T@m[:3,:3]).as_rotvec())
        if err>2e-5 or angle>1e-3:raise RuntimeError(f'IK residual: {err:.6g}m {angle:.6g}rad')
        return sol.x

def smooth(s):
    s=np.clip(s,0.,1.);return s*s*s*(10+s*(-15+6*s))

def target_pose(xyz):
    m=np.eye(4);m[:3,:3]=np.diag([-1.,1.,-1.]);m[:3,3]=xyz;return m

def phase(t):
    for end,name in [(1,'pregrasp'),(3,'approach'),(4,'grasp_hold'),(6,'close'),(7,'closed_hold'),(8,'test_lift'),(10,'lift'),(12,'lift_hold'),(15,'transfer'),(15.5,'transfer_hold'),(16.5,'preinsert'),(17,'preinsert_hold'),(19.5,'insert'),(20,'seat'),(21,'placed_hold'),(22,'open'),(22.5,'release_hold'),(25.5,'withdraw'),(26.5001,'final_hold')]:
        if t<end:return name
    return 'finished'

def nominal_pose(t,xy,goal,grasp_offset_m=0.):
    x,y=xy;gx,gy,gz=goal
    # Height here is TCP height. Object-relative correction replaces this after t12.
    high=.1195;grasp=.0395;pre=.0752;seated=.0446
    knots=[(0,[x,y,high]),(1,[x,y,high]),(3,[x,y,grasp]),(7,[x,y,grasp]),(8,[x,y,grasp+.01]),(10,[x,y,high]),(12,[x,y,high]),(15,[gx,gy,high]),(15.5,[gx,gy,high]),(16.5,[gx,gy,pre]),(17,[gx,gy,pre]),(19.5,[gx,gy,seated+.001]),(20,[gx,gy,seated]),(22.5,[gx,gy,seated]),(25.5,[gx,gy,seated+.08]),(26.5,[gx,gy,seated+.08])]
    for (ta,a),(tb,b) in zip(knots,knots[1:]):
        if t<=tb:return target_pose(np.array(a)+(np.array(b)-a)*smooth((t-ta)/(tb-ta))+np.array([0,0,grasp_offset_m]))
    return target_pose(np.array(knots[-1][1])+np.array([0,0,grasp_offset_m]))

def jaw_gap(t):
    if t<4:return .028
    if t<6:return .028+(.0112-.028)*smooth((t-4)/2)
    if t<21:return .0112
    if t<22:return .0112+(.028-.0112)*smooth(t-21)
    return .028
