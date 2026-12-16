"""Review RGB/depth/state capture; never claim missing FEM is complete."""
from pathlib import Path
import argparse,json,hashlib
import numpy as np
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('--episode',type=Path,required=True);a=p.parse_args();ep=a.episode.resolve();root=Path(__file__).resolve().parents[1]
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        while b:=f.read(1024*1024):h.update(b)
    return h.hexdigest()
def rows(p):return [json.loads(l) for l in p.read_text().splitlines()]
identity=json.loads((ep/'identity.json').read_text());cfg=identity['config'];clock=json.loads((ep/'clock.json').read_text());physics=json.loads((ep/'physics_step_evidence.json').read_text());runtime=json.loads((ep/'runtime_result.json').read_text());fs=rows(ep/'capture/frames.jsonl');commands=rows(ep/'commands240hz.jsonl');dt=clock['actual_dt_s'];start=clock['start_time_s'];step=clock['start_step'];cells=json.loads((root/'config/cells50_rectangle_v1.json').read_text())['cells']
checks={'frame_count':len(fs)==796,'command_count':len(commands)==6360,'frames_consecutive':[f['frame'] for f in fs]==list(range(796)),'stride8':[f['step'] for f in fs]==list(range(0,6361,8)),'commands_consecutive':[c['command'] for c in commands]==list(range(6360)),
        'actual_dt':abs(dt-float(np.float32(1/240)))<1e-10,'physx_callbacks':physics['callbacks_during_capture']==6360 and physics['dt_min_s']==physics['dt_max_s'] and abs(physics['dt_min_s']-dt)<1e-10,
        'observation_clock':all(abs(f['time_s']-f['step']*dt)<1e-10 and abs(f['world_time_s']-(start+f['step']*dt))<1e-6 for f in fs),
        'command_clock':all(c['issue_step']==step+i and c['end_step']==step+i+1 and abs(c['issue_time_s']-(start+i*dt))<1e-6 and abs(c['end_time_s']-(start+(i+1)*dt))<1e-6 for i,c in enumerate(commands)),
        'source_identity':sha(root/'generated/piper_g1ws_scene.usda')==cfg['source_scene_sha256'],
        'sampling_identity':sha(root/'config/cells50_rectangle_v1.json')==identity['sampling_manifest_sha256'] and cells[identity['cell']]['xy_m']==cfg['initial_xy_m'],
        'initial_pose':np.linalg.norm(np.array(fs[0]['object_world'])[:2,3]-cfg['initial_xy_m'])<.0002,
        'action_schema':all(len(c['joint_targets'])==8 and len(c['joint_names'])==8 and np.isfinite(c['joint_targets']).all() for c in commands),
        'render_alignment':all(set(f['camera_render_references'])=={'global','wrist','left','right'} and len(set(f['camera_render_references'].values()))==1 for f in fs),
        'render_advances':all(y['camera_render_references']['global']>x['camera_render_references']['global'] for x,y in zip(fs,fs[1:])),
        'physical_task_diagnostic':runtime['task_success'],'runtime_complete':runtime['clock_and_state_complete']}
goal=np.array(cfg['goal_support_world_m']);final=[f for f in fs if f['nominal_time_s']>=25.5];obj=np.array([f['object_world'] for f in final]);checks['final_window']=len(final)>=30 and final[-1]['frame']-final[0]['frame']+1==len(final)
checks['final_xy']=np.linalg.norm(obj[:,:2,3]-goal[:2],axis=1).max()<.00045;checks['final_z']=np.abs(obj[:,2,3]-goal[2]).max()<.002;checks['final_tilt']=np.arccos(np.clip(obj[:,2,2],-1,1)).max()<np.deg2rad(5);checks['final_motion']=np.ptp(obj[:,:3,3],axis=0).max()<.001
checks['finger_open']=all(abs(f['joint_positions'][f['joint_names'].index('joint7')]-.014)<.001 and abs(f['joint_positions'][f['joint_names'].index('joint8')]+.014)<.001 for f in final)
rack=json.loads((root/'generated/rack_target_evidence.json').read_text());local=np.array(rack['target_local_asset_mm'])/1000;target=np.array([local[0],-local[2],.005100000381469727,1.]);checks['rack_fixed']=all(np.max(np.abs(np.array(f['rack_world'])-fs[0]['rack_world']))<1e-9 for f in fs);checks['rack_target']=all(np.linalg.norm((np.array(f['rack_world'])@target)[:3]-goal)<1e-6 for f in fs)
rim=float(np.array(final[0]['rack_world'])[2,3])+.02535;directions=obj[:,:3,2];axis=obj[:,:3,3]+directions*((rim-obj[:,2,3])/directions[:,2])[:,None];checks['axis_at_rim']=np.linalg.norm(axis[:,:2]-goal[:2],axis=1).max()<.00045
profile=json.loads((ep/'grip_profile.json').read_text());checks['profile_identity']=profile==identity['grip_profile'] and sha(ep/'grip_profile.json')==identity['grip_profile_sha256'];gap=profile['closed_gap_m']/2
checks['closed_commands']=all(abs(c['joint_targets'][c['joint_names'].index('joint7')]-gap)<1e-9 and abs(c['joint_targets'][c['joint_names'].index('joint8')]+gap)<1e-9 for c in commands[1440:5040])
bad=[];file_manifest=[];released={s:[] for s in ['left','right']}
for f in fs:
    raw=ep/'capture/raw'/f'{f["frame"]:06}'
    for name in ['global','wrist']:
        path=raw/(name+'.png')
        try:
            with Image.open(path) as im:assert im.size==(640,480) and im.mode in ['RGB','RGBA'];im.verify()
        except Exception as exc:bad.append({'file':str(path),'error':str(exc)})
    for side in ['left','right']:
        path=raw/(side+'_optical.npz')
        try:
            with np.load(path) as z:
                depth=z['depth'];assert depth.shape==(100,64) and not np.isnan(depth).any();assert z['camera_world'].shape==(4,4) and np.isfinite(z['camera_world']).all();assert np.max(np.abs(z['object_world']-f['object_world']))<1e-9
                if f['frame']==0:checks[side+'_initial_no_hit']=not np.isfinite(depth).any()
                if f['nominal_time_s']>=25.5:released[side].append(not np.isfinite(depth).any())
        except Exception as exc:bad.append({'file':str(path),'error':str(exc)})
checks['raw_valid']=not bad
for side in released:checks[side+'_optical_released']=len(released[side])>=30 and all(released[side])
w=[f for f in fs if 6.9<=f['nominal_time_s']<=12];rel=np.array([f['object_in_tcp'] for f in w]);slip=float(rel[:,2,3].max()-rel[0,2,3]);checks['slip_under_0_5mm']=slip<.0005
geometry=json.loads((ep/'shell_rack_evidence.json').read_text());checks['shell_rack_clearance_2mm']=geometry['all_shells_above_rack_when_xy_overlap'] and geometry['min_vertical_clearance_when_xy_overlap_m']>=.002;checks['withdrawal_40mm']=geometry['final_min_shell_height_above_rack_m']>.04
times=np.array([f['world_time_s'] for f in fs]);heights=[]
for line in (ep/'rigid_contacts.jsonl').open():
    c=json.loads(line)
    if not 11<=c['world_time_s']-start<=12 or not any('/G1WS/' in c[k] for k in ['collider0','collider1']):continue
    f=fs[np.abs(times-c['world_time_s']).argmin()];inv=np.linalg.inv(f['object_world'])
    for point in c['contacts']:
        if np.linalg.norm(point['impulse_Ns'])>1e-8:heights.append(float((inv@np.r_[point['position_m'],1])[2]))
checks['loaded_upper_band_contact']=bool(heights) and min(heights)>=.0274
for p in sorted(ep.rglob('*')):
    if p.is_file():file_manifest.append({'path':str(p.relative_to(ep)),'bytes':p.stat().st_size,'sha256':sha(p)})
policy=json.loads((root/'config/task_success_policy.json').read_text());diagnostics={k:bool(checks.pop(k)) for k in policy['nonblocking_diagnostics'] if k in checks};checks={k:bool(v) for k,v in checks.items()};result={'status':'captured_pending_fem' if all(checks.values()) else 'capture_review_failed','checks':checks,'bad_files':bad,'task_success':bool(runtime['task_success']),'diagnostics':diagnostics,'task_policy':policy['schema'],'capture_data_valid':all(checks.values()),'downward_slip_m':slip,'min_loaded_contact_height_m':min(heights) if heights else None,'contact_band_is_uncertified_geometry':True,'cell':identity['cell'],'owner':str(ep),'source_scene_sha256':cfg['source_scene_sha256'],'sampling_manifest_sha256':identity['sampling_manifest_sha256'],'missing_modalities':['left_tactile','right_tactile'],'four_stream_complete':False,'FEM_release_verified':False,'archive_verified':False,'dataset_eligible':False,'production_accepted':False,'accepted_episodes':0}
dest=ep.parent/(ep.name+'_capture_review');dest.mkdir(exist_ok=True);(dest/'file_manifest_task_success_v1.json').write_text(json.dumps(file_manifest,indent=2)+'\n');result['file_manifest_sha256']=sha(dest/'file_manifest_task_success_v1.json');result['file_manifest_file']='file_manifest_task_success_v1.json';(dest/'result_task_success_v1.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
if not all(checks.values()):raise SystemExit(2)
