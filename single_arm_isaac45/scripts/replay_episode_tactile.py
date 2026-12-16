"""Official dual persistent FemSensor replay of every recorded optical frame.

Uses recorded actual object/camera poses; preserves 10*(step(nstep=3)+update)
per side per observation. Images are experimental, uncalibrated virtual gel.
"""
from pathlib import Path
import argparse,os,json,time,hashlib
os.environ['PYOPENGL_PLATFORM']='osmesa';os.environ['QT_API']='pyside6'
os.environ.setdefault('LP_NUM_THREADS','4')
import glfw
glfw.init_hint(glfw.PLATFORM,glfw.PLATFORM_NULL)
_create=glfw.create_window
def create(*a,**kw):
    glfw.default_window_hints();glfw.window_hint(glfw.CONTEXT_CREATION_API,glfw.OSMESA_CONTEXT_API);glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR,3);glfw.window_hint(glfw.CONTEXT_VERSION_MINOR,3);glfw.window_hint(glfw.OPENGL_PROFILE,glfw.OPENGL_CORE_PROFILE)
    return _create(*a,**kw)
glfw.create_window=create
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
from xensim.core import FemSensor,Matrix4x4
from xensim import PROJ_DIR
parser=argparse.ArgumentParser();parser.add_argument('--episode',type=Path,required=True);args=parser.parse_args()
episode=args.episode;dest=episode/'tactile';dest.mkdir(exist_ok=False)
frames=[json.loads(line) for line in (episode/'capture/frames.jsonl').read_text().splitlines()]
runtime=json.loads((episode/'runtime_result.json').read_text());assert runtime['clock_and_state_complete']
clock=json.loads((episode/'clock.json').read_text())
assert abs(clock['actual_dt_s']-float(np.float32(1/240)))<1e-10, 'Reject incorrect input physics frequency'
assert len(frames)==796 and [f['frame'] for f in frames]==list(range(796))
assert [f['step'] for f in frames]==list(range(0,6361,8))
assert abs(frames[-1]['time_s']-26.5)<1e-5
def convert(m):
    r=Rotation.from_matrix(m[:3,:3]).as_quat();return Matrix4x4.fromVector7d(*m[:3,3],r[3],*r[:3])
sensors={s:FemSensor(calibrate_file=PROJ_DIR/'assets/fem/g1-ws_table.npz',fem_file=str(PROJ_DIR/'assets/fem/g1-ws.npz'),depth_size=(64,100),visible=True,title=s) for s in ['left','right']}
baseline={};marker0={};force0={};summaries={s:[] for s in sensors};started=time.monotonic();done=0
try:
    with (dest/'frames.jsonl').open('w') as stream:
        for frame in frames:
            index=frame['frame'];raw=episode/'capture/raw'/f'{index:06}';row={'frame':index,'step':frame['step'],'time_s':frame['time_s'],'phase':frame['phase'],'sides':{}}
            for side,sensor in sensors.items():
                path=raw/f'{side}_optical.npz';d=np.load(path);depth=d['depth'];mapped=np.clip(np.where(np.isfinite(depth),depth,.006)-.005,-.004,.001)*500
                for _ in range(10):sensor.step(convert(d['object_world']),convert(d['camera_world']),mapped,nstep=3);sensor.update()
                rgb=np.asarray(sensor.get_image());marker=np.asarray(sensor.get_marker());force=np.asarray(sensor.get_force())
                assert rgb.shape==(700,400,3) and marker.shape==(20,11,3) and force.shape==(700,3)
                if side not in baseline:baseline[side]=rgb.copy();marker0[side]=marker.copy();force0[side]=force.copy()
                Image.fromarray(rgb.astype(np.uint8)).save(raw/f'{side}_tactile.png')
                np.savez_compressed(raw/f'{side}_fem.npz',marker=marker,force=force)
                stats={'rgb_mae_from_t0':float(np.abs(rgb.astype(float)-baseline[side]).mean()),'marker_max_displacement_sdk_units':float(np.linalg.norm(marker-marker0[side],axis=-1).max()),'force_norm_sdk_units':float(np.linalg.norm(force)),'force_difference_from_t0_sdk_units':float(np.linalg.norm(force-force0[side])),'depth_valid_pixels':int(np.isfinite(depth).sum()),'input_sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
                row['sides'][side]=stats;summaries[side].append(stats)
            stream.write(json.dumps(row)+'\n');stream.flush();done+=1
            if index%30==0:print(f'FEM frame {index}/795 t={frame["time_s"]:.2f}s phase={frame["phase"]} elapsed={time.monotonic()-started:.1f}s',flush=True)
    from OpenGL import GL
    result={'status':'tactile_replay_complete','frames':done,'persistent_instances':2,'worker_processes':1,'sequential_left_right':True,'updates_per_observation_per_side':10,'nstep':3,'experimental_virtual_gel':True,'uncalibrated':True,'production_accepted':False,'graphics_renderer':GL.glGetString(GL.GL_RENDERER).decode(),'sides':{},'wall_seconds':time.monotonic()-started}
    for side,stats in summaries.items():
        final=stats[-30:]
        result['sides'][side]={'max_rgb_mae':max(s['rgb_mae_from_t0'] for s in stats),'max_marker_displacement_sdk_units':max(s['marker_max_displacement_sdk_units'] for s in stats),'max_force_sdk_units':max(s['force_norm_sdk_units'] for s in stats),'release_final_window_rgb_mae_max':max(s['rgb_mae_from_t0'] for s in final),'release_final_window_force_difference_max':max(s['force_difference_from_t0_sdk_units'] for s in final)}
    (dest/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
except BaseException as exc:
    (dest/'failure.json').write_text(json.dumps({'error':str(exc),'frames_processed':done,'production_accepted':False},indent=2)+'\n');raise
finally:
    for sensor in sensors.values():sensor.terminate()
