"""Independent structural review and verified diagnostic archive, no acceptance."""
from pathlib import Path
import argparse,json,hashlib,tarfile,time
import numpy as np
from PIL import Image
parser=argparse.ArgumentParser();parser.add_argument('--episode',type=Path,required=True);args=parser.parse_args()
episode=args.episode.resolve();review=episode.parent/(episode.name+'_review');review.mkdir(exist_ok=False)
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        while b:=f.read(1024*1024):h.update(b)
    return h.hexdigest()
def rows(p):return [json.loads(l) for l in p.read_text().splitlines()]
frames=rows(episode/'capture/frames.jsonl');commands=rows(episode/'commands240hz.jsonl');identity=json.loads((episode/'identity.json').read_text());clock=json.loads((episode/'clock.json').read_text());runtime=json.loads((episode/'runtime_result.json').read_text());tactile=json.loads((episode/'tactile/result.json').read_text())
checks={};checks['frame_count']=len(frames)==796;checks['command_count']=len(commands)==6360
checks['consecutive_frames']=[f['frame'] for f in frames]==list(range(796));checks['stride8']=[f['step'] for f in frames]==list(range(0,6361,8));checks['command_sequence']=[c['command'] for c in commands]==list(range(6360))
dt=clock['actual_dt_s'];start=clock['start_time_s'];step=clock['start_step']
checks['actual_240hz_physics']=abs(dt-float(np.float32(1/240)))<1e-10
checks['actual_30hz_observation']=abs(8*dt-1/30)<1e-8
checks['actual_duration_26_5s']=abs(frames[-1]['time_s']-26.5)<1e-5
physics=json.loads((episode/'physics_step_evidence.json').read_text())
checks['actual_physx_callbacks']=physics['callbacks_during_capture']==6360 and abs(physics['dt_min_s']-float(np.float32(1/240)))<1e-10 and abs(physics['dt_max_s']-float(np.float32(1/240)))<1e-10
checks['world_time_matches_observations']=all(abs(f['world_time_s']-(start+f['step']*dt))<1e-6 for f in frames)
checks['observation_clock']=all(abs(f['time_s']-f['step']*dt)<1e-10 for f in frames)
checks['issue_step_clock']=all(c['issue_step']==step+i and c['end_step']==step+i+1 and abs(c['issue_time_s']-(start+i*dt))<1e-6 and abs(c['end_time_s']-(start+(i+1)*dt))<1e-6 for i,c in enumerate(commands))
checks['action_schema']=all(len(c['joint_targets'])==8 and len(c['joint_names'])==8 and np.isfinite(c['joint_targets']).all() for c in commands)
checks['rendered_frame_identity_across_modalities']=all(set(f.get('camera_render_references',{}))=={'global','wrist','left','right'} and len(set(f['camera_render_references'].values()))==1 for f in frames)
rendered_frames=[f.get('camera_render_references',{}).get('global',-1) for f in frames]
checks['rendered_frames_advance']=all(b>a for a,b in zip(rendered_frames,rendered_frames[1:]))
checks['initial_pose']=np.linalg.norm(np.array(frames[0]['object_world'])[:2,3]-identity['config']['initial_xy_m'])<.0002
checks['rack_fixed']=all(np.max(np.abs(np.array(f['rack_world'])-frames[0]['rack_world']))<1e-9 for f in frames)
root=Path(__file__).resolve().parents[1]
manifest=root/'config/cells50_rectangle_v1.json'
cells=json.loads(manifest.read_text())
checks['sampling_manifest_identity']=sha(manifest)==identity['sampling_manifest_sha256'] and cells['cells'][identity['cell']]['xy_m']==identity['config']['initial_xy_m']
checks['source_scene_identity']=sha(root/'generated/piper_g1ws_scene.usda')==identity['config']['source_scene_sha256']
if identity.get('grip_profile'):
    profile=json.loads((episode/'grip_profile.json').read_text())
    metadata=json.loads((episode/'capture/metadata.json').read_text())
    checks['grip_profile_identity']=profile==identity['grip_profile'] and metadata['grip_control']['profile']==profile and metadata['grip_control']['profile_sha256']==identity['grip_profile_sha256']
    closed=profile['closed_gap_m']/2
    checks['grip_closed_commands']=all(abs(c['joint_targets'][c['joint_names'].index('joint7')]-closed)<1e-9 and abs(c['joint_targets'][c['joint_names'].index('joint8')]+closed)<1e-9 for c in commands[1440:5040])
rack=json.loads((root/'generated/rack_target_evidence.json').read_text())
local=np.array(rack['target_local_asset_mm'])/1000
target_local=np.array([local[0],-local[2],.005100000381469727,1.])
expected=np.array(identity['config']['goal_support_world_m'])
checks['actual_rack_target']=all(np.linalg.norm((np.array(f['rack_world'])@target_local)[:3]-expected)<1e-6 for f in frames)
geometry=json.loads((episode/'shell_rack_evidence.json').read_text())
checks['sensor_adapter_shell_rack_separation']=geometry['all_shells_above_rack_when_xy_overlap']
checks['shell_withdrawal_above_40mm']=geometry['final_min_shell_height_above_rack_m']>.04
checks['tactile_count']=tactile['frames']==796
checks['tactile_history_contract']=tactile['persistent_instances']==2 and tactile['updates_per_observation_per_side']==10 and tactile['nstep']==3
checks['task_state_diagnostic']=runtime['task_success']
final=[f for f in frames if f['nominal_time_s']>=25.5]
objects=np.array([f['object_world'] for f in final])
checks['continuous_final_window']=len(final)>=30 and final[-1]['frame']-final[0]['frame']+1==len(final)
checks['independent_final_xy']=bool(np.max(np.linalg.norm(objects[:,:2,3]-expected[:2],axis=1))<.00045)
checks['independent_final_height']=bool(np.max(np.abs(objects[:,2,3]-expected[2]))<.002)
checks['independent_final_tilt']=bool(np.max(np.arccos(np.clip(objects[:,2,2],-1,1)))<np.deg2rad(5))
checks['independent_final_stability']=bool(np.ptp(objects[:,:3,3],axis=0).max()<.001)
checks['independent_finger_target_error_under_1mm']=all(abs(f['joint_positions'][f['joint_names'].index('joint7')]-.014)<.001 and abs(f['joint_positions'][f['joint_names'].index('joint8')]+.014)<.001 for f in final)
rim_z=float(np.array(final[0]['rack_world'])[2,3])+.02535
directions=objects[:,:3,2]
axis_points=objects[:,:3,3]+directions*((rim_z-objects[:,2,3])/directions[:,2])[:,None]
checks['independent_axis_at_rim_under_0_45mm']=bool(np.max(np.linalg.norm(axis_points[:,:2]-expected[:2],axis=1))<.00045)
bad=[]
for frame in frames:
    raw=episode/'capture/raw'/f'{frame["frame"]:06}'
    for name in ['global','wrist','left_tactile','right_tactile']:
        p=raw/f'{name}.png'
        try:
            with Image.open(p) as im:im.verify()
            with Image.open(p) as im:
                expected=(400,700) if name.endswith('tactile') else (640,480)
                if im.size!=expected:bad.append(str(p))
                if im.mode not in ('RGB','RGBA'):bad.append(str(p))
        except Exception:bad.append(str(p))
    for side in ['left','right']:
        try:
            with np.load(raw/f'{side}_optical.npz') as z:
                assert z['depth'].shape==(100,64) and z['object_world'].shape==(4,4) and z['camera_world'].shape==(4,4)
                assert not np.isnan(z['depth']).any()
                assert np.max(np.abs(z['object_world']-np.array(frame['object_world'])))<1e-9
            with np.load(raw/f'{side}_fem.npz') as z:assert z['marker'].shape==(20,11,3) and z['force'].shape==(700,3) and np.isfinite(z['force']).all()
        except Exception:bad.append(str(raw/side))
checks['raw_shapes_and_readability']=not bad
tactile_rows=rows(episode/'tactile/frames.jsonl')
checks['tactile_frame_alignment']=len(tactile_rows)==len(frames) and all(a['frame']==b['frame'] and a['step']==b['step'] and a['time_s']==b['time_s'] for a,b in zip(frames,tactile_rows))
checks['optical_input_hashes']=all(sha(episode/'capture/raw'/f'{f["frame"]:06}'/f'{side}_optical.npz')==f['sides'][side]['input_sha256'] for f in tactile_rows for side in ['left','right'])
for side,metrics in tactile['sides'].items():
    checks[side+'_contact_observed']=metrics['max_rgb_mae']>.1 and metrics['max_force_sdk_units']>0 and metrics['max_marker_displacement_sdk_units']>0
    checks[side+'_release_restored']=metrics['release_final_window_rgb_mae_max']<.1 and metrics['release_final_window_force_difference_max']<1e-5
    checks[side+'_initial_no_contact_depth']=tactile_rows[0]['sides'][side]['depth_valid_pixels']==0
policy=json.loads((root/'config/task_success_policy.json').read_text());diagnostics={name:bool(checks.pop(name)) for name in ['sensor_adapter_shell_rack_separation','shell_withdrawal_above_40mm','independent_axis_at_rim_under_0_45mm'] if name in checks}
checks={name:bool(value) for name,value in checks.items()}
result={'status':'diagnostic_review_passed' if all(checks.values()) else 'diagnostic_review_failed','checks':checks,'bad_files':bad,'diagnostics':diagnostics,'task_success_policy':policy,'task_success':bool(runtime['task_success']),'dataset_eligible':False,'experimental_qualified':False,'production_accepted':False,'accepted_episodes':0,'pending':['full end-effector clearance audit including L515/bracket','formal task_v2 mesh geometry acceptance','full-episode manual visibility review'],'experimental_virtual_gel':True,'uncalibrated':True,'archive_verified':False}
(review/'result.json').write_text(json.dumps(result,indent=2)+'\n')
manifest=[{'path':str(p.relative_to(episode)),'bytes':p.stat().st_size,'sha256':sha(p)} for p in sorted(episode.rglob('*')) if p.is_file()]
(review/'file_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
archive=review/(episode.name+'.tar.gz')
with tarfile.open(archive,'w:gz',compresslevel=1) as tar:tar.add(episode,arcname=episode.name)
lookup={episode.name+'/'+r['path']:r for r in manifest};verified=0
with tarfile.open(archive,'r:gz') as tar:
    for member in tar:
        if not member.isfile():continue
        entry=lookup.pop(member.name);h=hashlib.sha256();stream=tar.extractfile(member)
        while b:=stream.read(1024*1024):h.update(b)
        assert member.size==entry['bytes'] and h.hexdigest()==entry['sha256'];verified+=1
assert not lookup
result.update(archive_verified=True,archive_file=str(archive),archive_bytes=archive.stat().st_size,archive_sha256=sha(archive),archive_verified_files=verified)
(review/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
if not all(checks.values()):raise SystemExit(2)
