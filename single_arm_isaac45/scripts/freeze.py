from pathlib import Path
import hashlib,json
root=Path(__file__).resolve().parents[1]
files=[dict(path=str(p.relative_to(root)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for d in ['scripts','config','generated','sources','evidence','slurm'] for p in sorted((root/d).rglob('*')) if p.is_file() and '__pycache__' not in p.parts]
(root/'release_manifest.json').write_text(json.dumps(dict(schema='single_arm_greenscreen_isaac45_v1',files=files),indent=2)+'\n')
