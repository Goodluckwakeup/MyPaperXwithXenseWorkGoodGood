"""Versioned renderer profiles, separate from physics and optical sensor geometry."""
import json,hashlib,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def selected_profile():
    name=os.environ.get('PIPER_RENDER_PROFILE','baseline')
    profiles=json.loads((ROOT/'config/render_profiles.json').read_text())
    if name not in profiles:raise ValueError('Unknown PIPER_RENDER_PROFILE '+name)
    settings=profiles[name]
    return dict(name=name,settings=settings,sha256=hashlib.sha256(json.dumps(settings,sort_keys=True).encode()).hexdigest())
