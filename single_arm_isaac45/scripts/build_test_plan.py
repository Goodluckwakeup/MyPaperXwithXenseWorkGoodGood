"""New center-case plan. This is not the missing historical 6361-point plan."""
from pathlib import Path
import argparse,json,hashlib,time
import numpy as np
from piper_kinematics import PiperKinematics,nominal_pose,jaw_gap,phase
root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--xy',type=float,nargs=2);p.add_argument('--grasp-offset-mm',type=float,default=0.);args=p.parse_args()
args.output.mkdir(parents=True,exist_ok=False)
layout=json.loads((root/'config/scene_layout.json').read_text());xy=args.xy or layout['vial_sampling']['center_xy_m'];goal=json.loads((root/'generated/rack_target_evidence.json').read_text())['target_support_world_m']
cx,cy=layout['vial_sampling']['center_xy_m'];hx,hy=layout['vial_sampling']['half_extent_xy_m']
assert cx-hx<=xy[0]<=cx+hx and cy-hy<=xy[1]<=cy+hy
kin=PiperKinematics();q=np.array(json.loads((root/'generated/presentation_pose.json').read_text())['q_rad']);qs=[];tcp=[];times=np.arange(6361)/240
start=time.monotonic()
for i,t in enumerate(times):
    pose=nominal_pose(t,xy,goal,args.grasp_offset_mm/1000)
    if tcp and np.array_equal(pose,tcp[-1]):pass
    else:q=kin.ik(pose,q)
    qs.append(q.copy());tcp.append(pose)
    if i%1200==0:print('Plan state',i,'/',6361,flush=True)
qs=np.array(qs);speed=np.abs(np.diff(qs,axis=0))*240
if np.any(speed>kin.speed_limits*1.001):raise RuntimeError('URDF speed limit exceeded')
np.savez_compressed(args.output/'plan.npz',time_s=times,q=qs,tcp=np.array(tcp),gap=np.array([jaw_gap(t) for t in times]))
config={'schema':'piper_test_plan_v1','historical_plan':False,'duration_s':26.5,'physics_hz':240,'capture_hz':30,'state_points':6361,'command_intervals':6360,'expected_frames':796,'initial_xy_m':xy,'goal_support_world_m':goal,'max_joint_speed_rad_s':speed.max(0).tolist(),'urdf_speed_limits_rad_s':kin.speed_limits.tolist(),'geometry_collision_audit_complete':False,'source_scene_sha256':hashlib.sha256((root/'generated/piper_g1ws_scene.usda').read_bytes()).hexdigest(),'layout':layout,'plan_sha256':hashlib.sha256((args.output/'plan.npz').read_bytes()).hexdigest(),'build_seconds':time.monotonic()-start}
config['grasp_offset_m']=args.grasp_offset_mm/1000
(args.output/'config.json').write_text(json.dumps(config,indent=2)+'\n');print(json.dumps(config),flush=True)
