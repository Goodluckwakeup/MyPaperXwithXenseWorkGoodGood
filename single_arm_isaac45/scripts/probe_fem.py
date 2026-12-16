"""Official FemSensor API probe; synthetic depth is only an SDK diagnostic."""
from pathlib import Path
import os, json, time
os.environ.setdefault('QT_API','pyside6')
os.environ.setdefault('PYOPENGL_PLATFORM','osmesa')
import glfw
glfw.set_error_callback(lambda n,s: print('GLFW',n,s,flush=True))
glfw.init_hint(glfw.PLATFORM,glfw.PLATFORM_NULL)
_create_window=glfw.create_window
def _osmesa_window(*args,**kwargs):
    print('Creating OSMesa window',args[:3],flush=True)
    glfw.default_window_hints()
    glfw.window_hint(glfw.CONTEXT_CREATION_API,glfw.OSMESA_CONTEXT_API)
    glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR,3)
    glfw.window_hint(glfw.CONTEXT_VERSION_MINOR,3)
    glfw.window_hint(glfw.OPENGL_PROFILE,glfw.OPENGL_CORE_PROFILE)
    return _create_window(*args,**kwargs)
glfw.create_window=_osmesa_window
import numpy as np
from PIL import Image
from xensim.core import FemSensor, Matrix4x4
from xensim import PROJ_DIR
root=Path(__file__).resolve().parents[1];out=root/'evidence/fem_probe';out.mkdir(exist_ok=True)
print('Creating persistent left and right FemSensor',flush=True)
sensors=[FemSensor(calibrate_file=PROJ_DIR/'assets/fem/g1-ws_table.npz',
                   fem_file=str(PROJ_DIR/'assets/fem/g1-ws.npz'),depth_size=(64,100),
                   visible=True,title=f'Piper {side}') for side in ['left','right']]
pose=Matrix4x4.fromVector7d(0,0,0,1,0,0,0)
y,x=np.mgrid[:100,:64]
contact=np.full((100,64),.5,dtype=np.float32)
contact[((x-32)/12)**2+((y-50)/20)**2<1]=-.25
report={'diagnostic':'synthetic_depth_sdk_only','scene_contact_validated':False,'sides':{}}
try:
 for side,sensor in zip(['left','right'],sensors):
  data={};arrays={}
  for phase,depth in [('baseline',np.full((100,64),.5,dtype=np.float32)),('contact',contact),('release',np.full((100,64),.5,dtype=np.float32))]:
   t=time.monotonic()
   for _ in range(10):sensor.step(pose,pose,depth,nstep=3);sensor.update()
   rgb=np.asarray(sensor.get_image());marker=np.asarray(sensor.get_marker());force=np.asarray(sensor.get_force())
   arrays[phase]=rgb.copy()
   np.savez_compressed(out/f'{side}_{phase}.npz',rgb=rgb,marker=marker,force=force,depth_input=depth)
   Image.fromarray(rgb.astype(np.uint8)).save(out/f'{side}_{phase}.png')
   data[phase]={'rgb_shape':list(rgb.shape),'marker_shape':list(marker.shape),'force_shape':list(force.shape),
                'force_norm':float(np.linalg.norm(force)),'seconds':time.monotonic()-t}
   print(side,phase,data[phase],flush=True)
  data['contact_rgb_mae']=float(np.abs(arrays['contact'].astype(float)-arrays['baseline']).mean())
  data['release_rgb_mae']=float(np.abs(arrays['release'].astype(float)-arrays['baseline']).mean())
  report['sides'][side]=data
 (out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
finally:
 for s in sensors:s.terminate()
