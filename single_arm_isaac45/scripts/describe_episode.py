"""Describe a completed diagnostic without changing immutable runtime outcomes."""
from pathlib import Path
import argparse,json,hashlib,shutil
parser=argparse.ArgumentParser();parser.add_argument('--episode',type=Path,required=True);args=parser.parse_args()
root=Path(__file__).resolve().parents[1];episode=args.episode
runtime=json.loads((episode/'runtime_result.json').read_text());identity=json.loads((episode/'identity.json').read_text());tactile=json.loads((episode/'tactile/result.json').read_text());clock=json.loads((episode/'clock.json').read_text())
assert runtime['clock_and_state_complete'] and tactile['frames']==796
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
source=episode/'source';source.mkdir(exist_ok=False)
files=['scripts/render_profile.py','config/render_profiles.json','config/robot_base.json','evidence/single_arm_mount.json','release_manifest.json','scripts/camera_warmup_gate.py','config/grip_control.json','config/task_success_policy.json','evidence/final_mount.json','sources/piper_ros/src/piper_description/urdf/piper_description.urdf','scripts/test_episode.py','scripts/piper_kinematics.py','scripts/build_test_plan.py','scripts/replay_episode_tactile.py','scripts/review_episode.py','scripts/audit_episode_geometry.py','scripts/preview_episode.py','scripts/describe_episode.py','scripts/piper.py','evidence/tactile_requirements.txt','config/cells50_rectangle_v1.json','config/scene_layout.json','generated/assembly_manifest.json','generated/rack_target_evidence.json','generated/piper_g1ws_scene.usda','generated/wood.png','evidence/global_camera_alignment.json','evidence/xensesim_archive.json']
entries=[]
if identity.get('grip_profile'):
    profile=episode/'grip_profile.json'
    assert json.loads(profile.read_text())==identity['grip_profile']
    dest=source/'applied_grip_profile.json';shutil.copy2(profile,dest)
    entries.append({'path':'applied_grip_profile.json','bytes':dest.stat().st_size,'sha256':sha(dest),'role':'runtime_drive_and_closed_gap_override','original_profile_sha256':identity['grip_profile_sha256']})
for name in files:
    p=root/name;q=source/name;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q);entries.append({'path':name,'bytes':q.stat().st_size,'sha256':sha(q)})
for name in ['config.json','plan.npz']:
    p=Path(identity['plan'])/name;shutil.copy2(p,source/('original_'+name))
(source/'manifest.json').write_text(json.dumps(entries,indent=2)+'\n')
from xensim import PROJ_DIR
sdk=Path(PROJ_DIR)
sensor_sources=[]
for p in [sdk/'assets/fem/g1-ws.npz',sdk/'assets/fem/g1-ws_table.npz',*sdk.glob('*.so')]:sensor_sources.append({'path':str(p.relative_to(sdk)),'bytes':p.stat().st_size,'sha256':sha(p)})
metadata={'schema':'piper_diagnostic_capture_v1','cell':identity['cell'],'source_scene_sha256':identity['config']['source_scene_sha256'],'sampling_manifest_sha256':identity['sampling_manifest_sha256'],'plan_sha256':identity['config']['plan_sha256'],'duration_s_actual':6360*clock['actual_dt_s'],'physics_hz':240,'observation_hz':30,'observation_frames':796,'command_intervals':6360,'joint_schema':'six_arm_plus_two_prismatic_fingers','quaternion_convention':'matrix4x4_column_vectors_in_frame_records','units':{'position':'m','joint_revolute':'rad','joint_prismatic':'m','time':'s','FEM_force':'uncalibrated_SDK_units'},'modalities':{'global_rgb':{'file':'raw/{frame:06}/global.png','shape_hwc':[480,640,3]},'wrist_rgb':{'file':'raw/{frame:06}/wrist.png','shape_hwc':[480,640,3]},'left_tactile_rgb':{'file':'raw/{frame:06}/left_tactile.png','shape_hwc':[700,400,3]},'right_tactile_rgb':{'file':'raw/{frame:06}/right_tactile.png','shape_hwc':[700,400,3]}},'tactile_generation':{'method':'sequential_offline_replay_of_recorded_actual_mesh_depth_and_actual_poses','left_right_persistent_instances':2,'worker_processes':1,'updates_per_observation_per_side':10,'step_nstep':3,'mapping':'clip(where(isfinite(depth),depth,0.006)-0.005,-0.004,0.001)*500','reference_depth_m':.005,'virtual_inward_optical_shift_m':.002069706,'graphics_renderer':tactile['graphics_renderer'],'FEM_resource_hashes':sensor_sources},'experimental_virtual_gel':True,'uncalibrated':True,'production_accepted':False,'dataset_eligible':False,'accepted_episodes':0,'qualification':'diagnostic_pending_review'}
metadata['render_profile']=identity.get('render_profile')
metadata['grip_control']={'profile':identity.get('grip_profile'),'profile_sha256':identity.get('grip_profile_sha256'),'force_calibration':'unverified; drive limits are simulation settings, not measured hardware forces'}
(episode/'capture/metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
(episode/'capture/capture_manifest.json').write_text(json.dumps({'schema':'piper_diagnostic_manifest_v1','metadata_sha256':sha(episode/'capture/metadata.json'),'frames_sha256':sha(episode/'capture/frames.jsonl'),'commands_sha256':sha(episode/'commands240hz.jsonl'),'tactile_frame_journal_sha256':sha(episode/'tactile/frames.jsonl'),'raw_frame_directories':796,'four_stream_expected_images':3184,'runtime_outcome_record':'../runtime_result.json','runtime_file_is_pre_postprocessing_outcome':True},indent=2)+'\n')
print('Completed diagnostic metadata and source snapshot',flush=True)
