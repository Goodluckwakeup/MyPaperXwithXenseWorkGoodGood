"""Install the included dual-lab mount on the single-arm 50mm tabletop."""
from pathlib import Path
import json,hashlib
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,Sdf,Gf
root=Path(__file__).resolve().parents[1]
scene=root/'generated/piper_g1ws_scene.usda';template=root/'generated/mount_from_dual.usda'
s=Usd.Stage.Open(str(scene));donor=Usd.Stage.Open(str(template))
assert not s.GetPrimAtPath('/World/Mount'),'Mount already installed'
Sdf.CopySpec(donor.GetRootLayer(),'/World/Mount',s.GetRootLayer(),'/World/Mount')
Sdf.CopySpec(donor.GetRootLayer(),'/World/MountLooks',s.GetRootLayer(),'/World/MountLooks')
# Preserve the source's plate and upper clamp. Extend the lower clamp for a 50mm table.
for i in range(2):
    back=UsdGeom.Xformable(s.GetPrimAtPath(f'/World/Mount/ClampBack{i}'))
    for op in back.GetOrderedXformOps():
        v=list(op.Get())
        if op.GetOpType()==UsdGeom.XformOp.TypeTranslate:v[2]-=.0125
        elif op.GetOpType()==UsdGeom.XformOp.TypeScale:v[2]+=.025
        op.Set(type(op.Get())(*v))
    for name in ['ClampLower','Stud','Pad','Handle']:
        x=UsdGeom.Xformable(s.GetPrimAtPath(f'/World/Mount/{name}{i}'));x.AddTranslateOp(opSuffix='tableThickness').Set(Gf.Vec3d(0,0,-.025))
robot=UsdGeom.Xformable(s.GetPrimAtPath('/World/Robot'));robot.AddTranslateOp(opSuffix='mountHeight').Set(Gf.Vec3d(0,0,.009))
UsdPhysics.FixedJoint(s.GetPrimAtPath('/World/Robot/base_fixed')).CreateLocalPos0Attr(Gf.Vec3f(0,0,.009))
camera=UsdGeom.Camera.Define(s,'/World/BaseInspectionCamera')
camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(-.45,.46,.26),Gf.Vec3d(-.005,0,.035),Gf.Vec3d(0,0,1)).GetInverse())
camera.CreateFocalLengthAttr(30);camera.CreateHorizontalApertureAttr(20.955);camera.CreateVerticalApertureAttr(15.71625);camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
s.GetRootLayer().Save()
base=np.eye(4);base[2,3]=.009
(root/'config/robot_base.json').write_text(json.dumps(dict(world_from_base=base.tolist(),reason='9mm dual-lab mounting plate'),indent=2)+'\n')
report=dict(source='dual_piper_lab /World/Bench/MountRight',template_sha256=hashlib.sha256(template.read_bytes()).hexdigest(),plate_dimensions_m=[.1,.26,.009],plate_world_bounds_m=[[-.0585,-.13,0],[.0415,.13,.009]],robot_base_world_m=[0,0,.009],single_table_thickness_m=.05,donor_table_thickness_m=.025,lower_clamp_adjustment_m=-.025,back_clamp_extension_m=.025,world_targets_unchanged=True,geometry='copied dual-lab simplified fixtures, not hardware manufacturing certification')
(root/'evidence/single_arm_mount.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report))
