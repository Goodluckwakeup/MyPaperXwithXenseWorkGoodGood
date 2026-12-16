from pathlib import Path
from isaacsim import SimulationApp
app=SimulationApp({'headless':False,'create_new_stage':False,'multi_gpu':False})
try:
    from isaacsim.core.utils.stage import open_stage
    from omni.kit.viewport.utility import get_active_viewport
    open_stage(str(Path(__file__).resolve().parents[1]/'generated/piper_g1ws_scene.usda'))
    for _ in range(10):app.update()
    get_active_viewport().set_active_camera('/World/GlobalCamera')
    while app.is_running():app.update()
finally:app.close()
