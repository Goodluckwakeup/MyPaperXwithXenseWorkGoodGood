"""Conservative shell/rack clearance evidence using actual recorded joints.

When shell and rack XY bounds overlap, every shell vertex must remain above
the rack's highest vertex. This proves separation in those cases, without
claiming a full triangle/triangle distance audit or certified collision model.
"""
from pathlib import Path
import argparse,json,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom
from piper_kinematics import ROOT,PiperKinematics
p=argparse.ArgumentParser();p.add_argument('--episode',type=Path,required=True);args=p.parse_args();episode=args.episode
frames=[json.loads(l) for l in (episode/'capture/frames.jsonl').read_text().splitlines()]
stage=Usd.Stage.Open(str(ROOT/'generated/piper_g1ws_scene.usda'))
def world(path):return np.array(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
def transform_points(m,p):return p@m[:3,:3].T+m[:3,3]
rack=UsdGeom.Mesh(stage.GetPrimAtPath('/World/Rack/mesh'));rp=transform_points(world('/World/Rack/mesh'),np.array(rack.GetPointsAttr().Get()));rlo,rhi=rp.min(0),rp.max(0)
tree=ET.parse(ROOT/'sources/piper_ros/src/piper_description/urdf/piper_description.urdf').getroot();kin=PiperKinematics();origins={}
for i in (7,8):
 j=tree.find(f"joint[@name='joint{i}']");o=j.find('origin');m=np.eye(4);m[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy').split()))).as_matrix();m[:3,3]=list(map(float,o.get('xyz').split()));origins[i]=m
shells=[]
for i in (7,8):
 for suffix in ['G1WS/solid_0','SonglinAdapter/mesh']:
  path=f'/World/Robot/link{i}/'+suffix;mesh=UsdGeom.Mesh(stage.GetPrimAtPath(path));rel=np.linalg.inv(world(f'/World/Robot/link{i}'))@world(path)
  shells.append((i,suffix,transform_points(rel,np.array(mesh.GetPointsAttr().Get()))))
rows=[];fk_errors=[]
for frame in frames:
 names=frame['joint_names'];q=np.array([frame['joint_positions'][names.index(f'joint{i}')] for i in range(1,7)]);tcp=kin.fk(q);link6=tcp.copy();link6[:3,3]-=link6[:3,:3]@np.array([0,0,.118576923297]);fk_errors.append(float(np.linalg.norm(tcp[:3,3]-np.array(frame['tcp_world_actual'])[:3,3])))
 for i,name,points in shells:
  dis=np.eye(4);dis[2,3]=frame['joint_positions'][names.index(f'joint{i}')]*(1 if i==7 else -1)
  w=link6@origins[i]@dis;p=transform_points(w,points);lo,hi=p.min(0),p.max(0);overlap=bool(np.all(hi[:2]>=rlo[:2]) and np.all(lo[:2]<=rhi[:2]))
  rows.append({'frame':frame['frame'],'time_s':frame['time_s'],'shell':f'link{i}/{name}','xy_overlap':overlap,'shell_min_z_m':float(lo[2]),'rack_top_m':float(rhi[2]),'vertical_clearance_m':float(lo[2]-rhi[2]) if overlap else None})
over=[x for x in rows if x['xy_overlap']];final=[x for x in rows if x['time_s']>=25.5]
result={'method':'conservative_actual_joint_shell_vertex_bounds','overlapping_samples':len(over),'min_vertical_clearance_when_xy_overlap_m':min((x['vertical_clearance_m'] for x in over),default=None),'all_shells_above_rack_when_xy_overlap':all(x['vertical_clearance_m']>0 for x in over),'final_min_shell_height_above_rack_m':min(x['shell_min_z_m']-x['rack_top_m'] for x in final),'max_fk_vs_actual_tcp_position_error_m':max(fk_errors),'scope':'sensor housings and adapters only; L515/bracket collision fidelity remains unverified','complete_geometry_certification':False}
(episode/'shell_rack_evidence.json').write_text(json.dumps(result,indent=2)+'\n')
with (episode/'shell_rack_frames.jsonl').open('w') as f:
 for row in rows:f.write(json.dumps(row)+'\n')
print(json.dumps(result),flush=True)
