"""Independent multi-GPU capture and offline FEM launchers."""
import argparse, subprocess, sys, os, json, time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('action',choices=['capture','fem','status','plan'])
p.add_argument('--output',type=Path,required=True)
p.add_argument('--gpus',type=int,nargs='+',default=[0,1,2,3])
p.add_argument('--workers',type=int,default=4)
a=p.parse_args();a.output=a.output.expanduser().resolve()
if len(set(a.gpus))!=len(a.gpus) or not a.gpus or min(a.gpus)<0:p.error('GPU indices must be distinct and nonnegative')
if a.workers<1:p.error('workers must be positive')
shards=[dict(gpu=g,cells=[c for c in range(50) if c%len(a.gpus)==i],directory=f'gpu{g}') for i,g in enumerate(a.gpus)]
if a.action=='plan':print(json.dumps(shards,indent=2));sys.exit()
a.output.mkdir(parents=True,exist_ok=True)
if a.action=='status':
    for path in sorted(a.output.glob('gpu*/status.json')):print(path.parent.name,path.read_text())
    print('Capture receipts',len(list(a.output.glob('gpu*/cell*/capture_receipt.json'))),'/50')
    print('FEM receipts',len(list(a.output.glob('gpu*/cell*/fem_receipt.json'))),'/50');sys.exit()
def run(command,log,env):
    with log.open('a') as stream:
        proc=subprocess.run(command,env=env,stdout=stream,stderr=subprocess.STDOUT)
    if proc.returncode:raise RuntimeError(f'Worker failed with {proc.returncode}, see {log}')
if a.action=='capture':
    inventory=subprocess.check_output(['nvidia-smi','--query-gpu=index','--format=csv,noheader'],text=True)
    available={int(x.strip()) for x in inventory.splitlines()}
    if not set(a.gpus)<=available:raise RuntimeError(f'Requested GPUs {a.gpus}, available {sorted(available)}')
    manifest=a.output/'shards.json'
    if manifest.exists() and json.loads(manifest.read_text())!=shards:raise RuntimeError('Existing batch uses different sharding; choose a new output directory')
    manifest.write_text(json.dumps(shards,indent=2))
    def capture(shard):
        env=os.environ.copy();env['PIPER_GPU_INDEX']=str(shard['gpu'])
        # Kit selects the physical Vulkan GPU explicitly. CPU physics is retained.
        run([sys.executable,str(ROOT/'scripts/piper.py'),'batch','--output',str(a.output/shard['directory']),'--cells',*map(str,shard['cells'])],a.output/f'gpu{shard["gpu"]}.log',env)
    with ThreadPoolExecutor(max_workers=len(shards)) as pool:list(pool.map(capture,shards))
else:
    episodes=sorted(a.output.glob('gpu*/cell*/episode'))
    if not episodes:raise RuntimeError('No captured episodes in this output directory')
    def fem(ep):
        receipt=ep.parent/'fem_receipt.json'
        if receipt.exists():
            import hashlib
            data=json.loads(receipt.read_text());archive=ep.parent/'episode_review/episode.tar.gz'
            h=hashlib.sha256()
            with archive.open('rb') as stream:
                while chunk:=stream.read(1024*1024):h.update(chunk)
            if h.hexdigest()!=data['archive_sha256']:raise RuntimeError('Existing FEM archive hash mismatch')
            return
        if not (ep.parent/'capture_receipt.json').exists():raise RuntimeError(f'Incomplete capture {ep}')
        run([sys.executable,str(ROOT/'scripts/piper.py'),'fem','--episode',str(ep)],ep.parent/'fem.log',os.environ.copy())
        data=json.loads((ep.parent/'episode_review/result.json').read_text())
        if not data['archive_verified'] or data['status']!='diagnostic_review_passed':raise RuntimeError(f'FEM review failed {ep}')
        tmp=receipt.with_suffix('.tmp');tmp.write_text(json.dumps(dict(archive_sha256=data['archive_sha256'],status='four_streams_verified')));tmp.replace(receipt)
    with ThreadPoolExecutor(max_workers=a.workers) as pool:list(pool.map(fem,episodes))
print('Completed',a.action,flush=True)
