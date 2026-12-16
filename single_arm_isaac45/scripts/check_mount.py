"""Check the copied fixtures, materials, installation height and FK convention."""
from pathlib import Path
import json,hashlib
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade
from piper_kinematics import PiperKinematics
root=Path(__file__).resolve().parents[1];scene=root/'generated/piper_g1ws_scene.usda'
s=Usd.Stage.Open(str(scene));bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
def box(path):
 r=bounds.ComputeWorldBound(s.GetPrimAtPath(path)).ComputeAlignedRange()
 return np.array(r.GetMin()),np.array(r.GetMax())
lo,hi=box('/World/Mount/Plate')
assert np.allclose(lo,[-.0585,-.13,0],atol=2e-7),(lo,hi)
assert np.allclose(hi,[.0415,.13,.009],atol=2e-7),(lo,hi)
base=np.array(UsdGeom.Xformable(s.GetPrimAtPath('/World/Robot/base_link')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
assert np.allclose(base,PiperKinematics().world_from_base,atol=1e-8)
anchor=UsdPhysics.FixedJoint(s.GetPrimAtPath('/World/Robot/base_fixed'))
assert np.allclose(anchor.GetLocalPos0Attr().Get(),[0,0,.009],atol=1e-8)
for i in range(2):
 assert abs(box(f'/World/Mount/Pad{i}')[1][2]+.05)<1e-7
 assert abs(box(f'/World/Mount/ClampJaw{i}')[0][2]-.009)<1e-7
 for name in ['ClampBack','ClampJaw','ClampLower','Stud','Pad','Handle']:
  assert s.GetPrimAtPath(f'/World/Mount/{name}{i}')
for prim in Usd.PrimRange(s.GetPrimAtPath('/World/Mount')):
 if prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube):
  assert UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0],prim.GetPath()
report=dict(scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),plate_min_m=lo.tolist(),plate_max_m=hi.tolist(),base_world=base.tolist(),clamp_pad_top_m=-.05,clamp_jaw_bottom_m=.009,materials_resolved=True,passed=True)
print(json.dumps(report,indent=2))
