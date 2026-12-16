"""Portable single-arm CLI. Run with system Python 3.10+, never edits installations."""
import argparse, os, sys, subprocess, json, time, hashlib, fcntl
from pathlib import Path
from render_profile import selected_profile
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('action',choices=['check','view','capture','fem','batch'])
p.add_argument('--isaac-root',default=os.environ.get('ISAAC_ROOT'))
p.add_argument('--xense-root',default=os.environ.get('XENSE_ROOT'),help='Directory containing pip_prebundle')
p.add_argument('--tactile-python',default=os.environ.get('TACTILE_PYTHON'))
p.add_argument('--output',type=Path,default=ROOT/'outputs')
p.add_argument('--episode',type=Path)
p.add_argument('--cell',type=int,default=27)
p.add_argument('--cells',type=int,nargs='+',default=list(range(50)))
a=p.parse_args()
if not a.isaac_root:p.error('Set ISAAC_ROOT to the Isaac Sim 4.5.0 installation')
isaac=Path(a.isaac_root).expanduser().resolve()
version=(isaac/'VERSION').read_text().strip()
if not version.startswith('4.5.0'):raise RuntimeError('Expected Isaac Sim 4.5.0, got '+version)
env=os.environ.copy()
for key in ['CONDA_PREFIX','PYTHONEXE','PYTHONPATH','LD_LIBRARY_PATH']:env.pop(key,None)
env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4',MKL_NUM_THREADS='1')
python=[str(isaac/'python.sh')]
usd=list((isaac/'extscache').glob('omni.usd.libs-*'))
if len(usd)!=1:raise RuntimeError('Cannot uniquely locate bundled USD library')
# python.sh adds Isaac bundled numerical modules. USD is needed outside SimulationApp.
env['PYTHONPATH']=str(usd[0]);env['LD_LIBRARY_PATH']=str(usd[0]/'bin')
def run(name,args=(),environment=None,interpreter=None):
    subprocess.run([*(interpreter or python),str(ROOT/'scripts'/name),*map(str,args)],cwd=ROOT,env=environment or env,check=True)
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def verify():
    for entry in json.loads((ROOT/'release_manifest.json').read_text())['files']:
        if digest(ROOT/entry['path'])!=entry['sha256']:raise RuntimeError('Changed release file '+entry['path'])
def tactile_env():
    if not a.xense_root or not a.tactile_python:raise RuntimeError('Set XENSE_ROOT and TACTILE_PYTHON for offline FEM')
    vendor=Path(a.xense_root).expanduser().resolve()/'pip_prebundle'
    for name in ['g1-ws.npz','g1-ws_table.npz']:
        if not (vendor/'xensim/assets/fem'/name).is_file():raise RuntimeError('Missing XenseSim FEM resource '+name)
    e=env.copy();e.pop('PYTHONPATH',None);e.pop('LD_LIBRARY_PATH',None)
    if os.environ.get('OSMESA_LIBRARY_DIR'):e['LD_LIBRARY_PATH']=os.environ['OSMESA_LIBRARY_DIR']
    e.update(OMP_NUM_THREADS='1',LP_NUM_THREADS='4',PYOPENGL_PLATFORM='osmesa',QT_API='pyside6')
    bootstrap='import sys,runpy; sys.path.append(sys.argv.pop(1)); target=sys.argv.pop(1); sys.argv[0]=target; sys.path.insert(0,str(__import__("pathlib").Path(target).parent)); runpy.run_path(target,run_name="__main__")'
    return e,[a.tactile_python,'-c',bootstrap,str(vendor)]
def capture(cell):
    if not 0<=cell<50:raise ValueError('cell must be 0..49')
    a.output.mkdir(parents=True,exist_ok=True)
    folder=a.output/f'cell{cell:02}'
    if (folder/'capture_receipt.json').exists():
        receipt=json.loads((folder/'capture_receipt.json').read_text())
        if receipt.get('render_profile_sha256')!=selected_profile()['sha256']:raise RuntimeError('Resume render profile changed; use a new output directory')
        for item in receipt['files']:
            if digest(folder/item['path'])!=item['sha256']:raise RuntimeError('Resume hash mismatch '+item['path'])
        if receipt['scene_sha256']!=digest(ROOT/'generated/piper_g1ws_scene.usda'):raise RuntimeError('Resume scene changed')
        print('Already verified',cell,flush=True);return
    folder.mkdir(exist_ok=False)
    xy=json.loads((ROOT/'config/cells50_rectangle_v1.json').read_text())['cells'][cell]['xy_m']
    run('build_test_plan.py',['--output',folder/'plan','--xy',*xy,'--grasp-offset-mm',2])
    run('test_episode.py',['--plan',folder/'plan','--output',folder/'episode','--cell',cell,'--contact-report'])
    run('audit_episode_geometry.py',['--episode',folder/'episode'])
    run('review_capture_pending_fem.py',['--episode',folder/'episode'])
    report=json.loads((folder/'episode_capture_review/result_task_success_v1.json').read_text())
    if not report['capture_data_valid']:raise RuntimeError('Capture validation failed')
    files=[dict(path=str(q.relative_to(folder)),sha256=digest(q)) for q in folder.rglob('*') if q.is_file()]
    receipt=dict(cell=cell,render_profile_sha256=selected_profile()['sha256'],scene_sha256=digest(ROOT/'generated/piper_g1ws_scene.usda'),files=files,status='captured_pending_fem')
    temp=folder/'receipt.tmp';temp.write_text(json.dumps(receipt,indent=2));temp.replace(folder/'capture_receipt.json')
verify()
if a.action=='check':
    run('check_release.py')
    if a.xense_root:
        e,py=tactile_env();run('check_fem.py',environment=e,interpreter=py)
elif a.action=='view':run('view.py')
elif a.action in ['capture','batch']:
    a.output=a.output.expanduser().resolve();a.output.mkdir(parents=True,exist_ok=True)
    with (a.output/'RUN.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for cell in ([a.cell] if a.action=='capture' else a.cells):
            temp=a.output/'status.tmp';temp.write_text(json.dumps(dict(stage='capture',cell=cell,time=time.time())));temp.replace(a.output/'status.json')
            capture(cell)
        (a.output/'status.json').write_text(json.dumps(dict(stage='completed_pending_fem',time=time.time())))
elif a.action=='fem':
    if not a.episode:p.error('--episode is required')
    ep=a.episode.expanduser().resolve();e,py=tactile_env()
    # Verify the input capture before the first tactile output is written.
    receipt=json.loads((ep.parent/'capture_receipt.json').read_text())
    if receipt['scene_sha256']!=digest(ROOT/'generated/piper_g1ws_scene.usda'):raise RuntimeError('FEM scene identity mismatch')
    for item in receipt['files']:
        if digest(ep.parent/item['path'])!=item['sha256']:raise RuntimeError('Capture input changed '+item['path'])
    with (ep.parent/'FEM.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run('replay_episode_tactile.py',['--episode',ep],e,py)
        run('describe_episode.py',['--episode',ep],e,py)
        run('review_episode.py',['--episode',ep],e,py)
        # Optional preview requires ffmpeg and does not affect the verified archive.
        print('Four streams and archive verified. Preview optionally with preview_episode.py.',flush=True)
