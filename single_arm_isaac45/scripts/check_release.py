from pathlib import Path
import numpy, scipy
from PIL import Image
from pxr import Usd, UsdGeom, Sdf
root=Path(__file__).resolve().parents[1]
stage=Usd.Stage.Open(str(root/'generated/piper_g1ws_scene.usda'))
for name in ['/World/Robot','/World/Vial/mesh','/World/Rack/mesh','/World/GlobalCamera','/World/Robot/link6/L515/RGB']:
    assert stage.GetPrimAtPath(name),name
for prim in stage.Traverse():
    for attr in prim.GetAttributes():
        if attr.GetTypeName()==Sdf.ValueTypeNames.Asset:
            val=attr.Get()
            if val and val.path:assert val.resolvedPath, (prim.GetPath(),val.path)
print('Scene, asset references and numerical dependencies OK')
for path in ['/World/GlobalCamera','/World/Robot/link6/L515/RGB']:
    print(path, UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
