"""Real PhysX diagnostic for a new Piper plan; no accepted dataset is produced.

--state-only uses CPU physics and explicitly records missing visual/tactile data.
The bottle is reset during initialization only; subsequent motion is physical.
"""
from pathlib import Path
import argparse,json,time,hashlib,traceback,os
parser=argparse.ArgumentParser();parser.add_argument('--plan',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--state-only',action='store_true');parser.add_argument('--cell',type=int,default=-1)
parser.add_argument('--grip-profile',type=Path);parser.add_argument('--grasp-probe',action='store_true');parser.add_argument('--contact-report',action='store_true');args=parser.parse_args()
root=Path(__file__).resolve().parents[1];args.output.mkdir(parents=True,exist_ok=False);out=args.output
config=json.loads((args.plan/'config.json').read_text())
assert hashlib.sha256((root/'generated/piper_g1ws_scene.usda').read_bytes()).hexdigest()==config['source_scene_sha256']
assert hashlib.sha256((args.plan/'plan.npz').read_bytes()).hexdigest()==config['plan_sha256']
identity={'cell':args.cell,'plan':str(args.plan.resolve()),'config':config,'state_only':args.state_only,'started_unix':time.time(),'accepted_episodes':0}
profile_path=args.grip_profile or root/'config/grip_control.json'
grip_profile=json.loads(profile_path.read_text()) if profile_path.exists() else None
if args.grip_profile and grip_profile is None:raise FileNotFoundError(profile_path)
if grip_profile:
    identity['grip_profile']=grip_profile;identity['grip_profile_sha256']=hashlib.sha256(profile_path.read_bytes()).hexdigest()
identity['grasp_probe']=args.grasp_probe
identity['rigid_contact_report']=args.contact_report
if args.cell>=0:
    manifest=root/'config/cells50_rectangle_v1.json';cells=json.loads(manifest.read_text());assert cells['cells'][args.cell]['xy_m']==config['initial_xy_m']
    identity['sampling_manifest_sha256']=hashlib.sha256(manifest.read_bytes()).hexdigest()
from render_profile import selected_profile
render_profile=selected_profile()
identity['render_profile']=render_profile
(out/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
app=None;observations=[];issued=0;calibration=None;failure=None;stage_name='initialization';started=time.monotonic()
result={'status':'initializing','task_success':False,'raw_complete':False,'dataset_eligible':False,'production_accepted':False,'accepted_episodes':0,'state_only':args.state_only}
try:
    from isaacsim import SimulationApp
    launch={'headless':True,'width':640,'height':480,'renderer':'RayTracedLighting','multi_gpu':False,'anti_aliasing':0,'limit_cpu_threads':8,'create_new_stage':False,
            'active_gpu':int(os.environ.get('PIPER_GPU_INDEX','0')),'physics_gpu':int(os.environ.get('PIPER_GPU_INDEX','0')),
            'extra_args':['--/app/hydraEngine/waitIdle=true','--/app/updateOrder/checkForHydraRenderComplete=1000']}
    if not args.state_only:launch.update(render_profile['settings'])
    # Use the verified official rendering experience when collecting cameras.
    # The experimental minimal experience can return empty render products.
    experience=''
    if args.state_only:
        import tempfile
        with tempfile.NamedTemporaryFile(mode='w',suffix='.kit',delete=False) as kitfile:
            kitfile.write((root/'config/piper_physics.kit').read_text().replace('@ISAAC_ROOT@',os.environ['ISAAC_PATH']))
            experience=kitfile.name
    try:
        app=SimulationApp(launch,experience=experience)
        (out/'render_profile.json').write_text(json.dumps(dict(requested=render_profile,state_only=args.state_only,launcher_renderer=launch['renderer'],launcher_anti_aliasing=launch['anti_aliasing']),indent=2)+'\n')
    finally:
        if experience:Path(experience).unlink(missing_ok=True)
    import numpy as np
    from scipy.spatial.transform import Rotation,Slerp
    from pxr import Usd,UsdGeom,Gf,Sdf,UsdPhysics,PhysxSchema,PhysicsSchemaTools
    import omni.usd,omni.physx,carb
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation,SingleRigidPrim
    from isaacsim.core.utils.stage import open_stage
    from isaacsim.core.utils.types import ArticulationAction
    from piper_kinematics import PiperKinematics,TCP_OFFSET,phase,smooth,nominal_pose
    base_nominal_pose=nominal_pose
    def nominal_pose(t,xy,goal):return base_nominal_pose(t,xy,goal,config.get('grasp_offset_m',0.))
    kin=PiperKinematics();data=np.load(args.plan/'plan.npz');qs=data['q'].copy();tcp_plan=data['tcp'].copy();gaps=data['gap']
    if grip_profile:
        base_closed=float(gaps.min());mask=gaps<.028-1e-12
        gaps[mask]=.028+(gaps[mask]-.028)*((.028-grip_profile['closed_gap_m'])/(.028-base_closed))
    settings=carb.settings.get_settings();settings.set('/physics/updateToUsd',True);settings.set('/physics/updateVelocitiesToUsd',True)
    open_stage(str(root/'generated/piper_g1ws_scene.usda'))
    for _ in range(10):app.update()
    stage=omni.usd.get_context().get_stage()
    if grip_profile:
        for name in ['joint7','joint8']:
            drive=UsdPhysics.DriveAPI(stage.GetPrimAtPath('/World/Robot/'+name),'linear')
            drive.GetStiffnessAttr().Set(grip_profile['stiffness_N_per_m'])
            drive.GetDampingAttr().Set(grip_profile['damping_Ns_per_m'])
            drive.GetMaxForceAttr().Set(grip_profile['max_force_N_per_finger'])
        (out/'grip_profile.json').write_text(json.dumps(grip_profile,indent=2)+'\n')
    contact_subscription=None;contact_journal=None
    if args.contact_report:
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath('/World/Vial')).CreateThresholdAttr(0.)
        contact_journal=(out/'rigid_contacts.jsonl').open('w',buffering=1)
        def record_contacts(headers,points):
            for h in headers:
                contacts=points[h.contact_data_offset:h.contact_data_offset+h.num_contact_data]
                row={'world_time_s':world.current_time,'type':str(h.type),
                     'collider0':str(PhysicsSchemaTools.intToSdfPath(h.collider0)),
                     'collider1':str(PhysicsSchemaTools.intToSdfPath(h.collider1)),
                     'contacts':[{'position_m':list(p.position),'normal':list(p.normal),'impulse_Ns':list(p.impulse),'separation_m':float(p.separation)} for p in contacts]}
                contact_journal.write(json.dumps(row)+'\n')
        contact_subscription=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(record_contacts)
    # The sampling marker is a diagnostic overlay, not a policy observation.
    marker=stage.GetPrimAtPath('/World/VialSamplingBoundary')
    if marker:UsdGeom.Imageable(marker).MakeInvisible()
    stage.GetPrimAtPath('/World/Vial').GetAttribute('xformOp:translate').Set(Gf.Vec3d(*config['initial_xy_m'],0))
    scene_prim=stage.GetPrimAtPath('/World/Physics')
    scene_prim.CreateAttribute('physxScene:timeStepsPerSecond',Sdf.ValueTypeNames.Float).Set(240.)
    from isaacsim.core.simulation_manager import SimulationManager
    # Pinned Isaac 4.5 compatibility: its native scene-addition callback fails
    # to register an existing USD PhysicsScene, so get_physics_dt falls back
    # to 60Hz even though the real scene specifies 240Hz. Reconcile the empty
    # registry with that real schema. Do not override dt getters or timestamps.
    registration_repaired=not SimulationManager._physics_scene_apis
    if registration_repaired:
        SimulationManager._physics_scene_apis[str(scene_prim.GetPath())]=PhysxSchema.PhysxSceneAPI(scene_prim)
    world=World(physics_dt=1/240,rendering_dt=1/30,physics_prim_path='/World/Physics',stage_units_in_meters=1,backend='numpy',device='cpu')
    arm=world.scene.add(SingleArticulation(prim_path='/World/Robot',name='piper'))
    vial=world.scene.add(SingleRigidPrim(prim_path='/World/Vial',name='vial'))
    cameras={};optical={}
    if not args.state_only:
        from PIL import Image
        from isaacsim.sensors.camera import Camera
        for name,path in [('global','/World/GlobalCamera'),('wrist','/World/Robot/link6/L515/RGB')]:
            c=Camera(prim_path=path,name=name,frequency=-1,resolution=(640,480));c.initialize();c.set_clipping_range(.01,100);cameras[name]=c
        for side in ['left','right']:
            prefix='/World/Optical_'+side;UsdGeom.Xform.Define(stage,prefix);UsdGeom.Xform.Define(stage,prefix+'/Vial').AddTransformOp()
            Sdf.CopySpec(stage.GetRootLayer(),'/World/Vial/mesh',stage.GetRootLayer(),prefix+'/Vial/mesh')
            p=stage.GetPrimAtPath(prefix+'/Vial/mesh');p.RemoveAPI(UsdPhysics.CollisionAPI);p.RemoveAPI(UsdPhysics.MeshCollisionAPI)
            c=Camera(prim_path=prefix+'/Camera',name=side,frequency=-1,resolution=(64,100));c.initialize();c.set_projection_mode('orthographic');c.set_horizontal_aperture(.0195);c.set_clipping_range(.0001,.006);c.add_distance_to_image_plane_to_frame();optical[side]=c
    world.reset();world.set_simulation_dt(physics_dt=1/240,rendering_dt=1/30)
    scenes=[str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if scenes!=['/World/Physics']:raise RuntimeError(f'Unexpected physics scenes: {scenes}')
    print('Physics registered scenes',list(SimulationManager._physics_scene_apis),'authored Hz',scene_prim.GetAttribute('physxScene:timeStepsPerSecond').Get(),'actual dt',world.get_physics_dt(),flush=True)
    if abs(world.get_physics_dt()-1/240)>1e-8:raise RuntimeError(f'Physics frequency contract rejected: dt={world.get_physics_dt()}')
    names=arm.dof_names;indices=[names.index(f'joint{i}') for i in range(1,7)]
    def command(q,gap):
        a=np.zeros(8);a[indices]=q;a[names.index('joint7')]=gap/2;a[names.index('joint8')]=-gap/2;return a
    initial=command(qs[0],gaps[0]);arm.set_joint_positions(initial);arm.set_joint_velocities(np.zeros(8));arm.apply_action(ArticulationAction(joint_positions=initial))
    vial.set_world_pose(np.array([*config['initial_xy_m'],0.]),np.array([1.,0,0,0]));vial.set_linear_velocity(np.zeros(3));vial.set_angular_velocity(np.zeros(3))
    def usd_matrix(path):return np.array(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    def actual_tcp():
        m=usd_matrix('/World/Robot/link6');m[:3,3]+=m[:3,:3]@TCP_OFFSET;return m
    def object_matrix():
        p,q=vial.get_world_pose();m=np.eye(4);m[:3,:3]=Rotation.from_quat([*q[1:],q[0]]).as_matrix();m[:3,3]=p;return m
    def sync_usd():omni.physx.get_physx_interface().update_transformations(False,True,True,False)
    physical_step_dts=[]
    world.add_physics_callback('piper_actual_step_dt',lambda step_dt:physical_step_dts.append(float(step_dt)))
    stage_name='warmup';consecutive=0
    for warmup in range(120):
        world.step(render=False);sync_usd();a=actual_tcp();b=kin.fk(arm.get_joint_positions()[indices]);err=np.linalg.norm(a[:3,3]-b[:3,3]);ang=np.linalg.norm(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).as_rotvec())
        consecutive=consecutive+1 if err<.0005 and ang<np.deg2rad(.2) and np.max(np.abs(arm.get_joint_positions()-initial))<.002 else 0
        if consecutive>=3:break
    else:raise RuntimeError(f'Warmup FK/USD mismatch {err}m {ang}rad')
    if not args.state_only:
        stage_name='camera_warmup'
        from camera_warmup_gate import CameraWarmupGate
        gate=CameraWarmupGate(time.monotonic());previous_rgb=None;camera_warmup=0;last_report=-1.;difference=None;previous_ready=False
        while True:
            world.render()
            rgb_data={name:c.get_rgba() for name,c in cameras.items()}
            depth_data={name:c._custom_annotators['distance_to_image_plane'].get_data() for name,c in optical.items()}
            ready=all(v is not None and v.shape==(480,640,4) for v in rgb_data.values()) and all(v is not None and v.shape==(100,64) for v in depth_data.values())
            if ready:
                current_rgb=rgb_data['global'][:,:,:3].copy()
                difference=float(np.abs(current_rgb.astype(float)-previous_rgb).mean()) if previous_rgb is not None else float('inf')
                previous_rgb=current_rgb.astype(float)
            else:previous_rgb=None;difference=None
            now=time.monotonic();diagnostics={'render_index':camera_warmup,'elapsed_s':now-gate.started,'ready':ready,'rgb_shapes':{name:list(v.shape) if v is not None else None for name,v in rgb_data.items()},'depth_direct_shapes':{name:list(v.shape) if v is not None else None for name,v in depth_data.items()},'difference':difference,'ready_frames':gate.ready_frames,'stable_renders':gate.stable_frames}
            if now-last_report>=1. or ready!=previous_ready:
                print('Camera readiness:',diagnostics,flush=True)
                with (out/'camera_warmup_diagnostics.jsonl').open('a') as debug:debug.write(json.dumps(diagnostics)+chr(10))
                last_report=now
            previous_ready=ready
            if gate.update(now,ready,difference):break
            camera_warmup+=1
            if not ready:time.sleep(.02)
        (out/'camera_warmup_result.json').write_text(json.dumps({'first_output_s':gate.first_ready-gate.started,'stabilization_s':time.monotonic()-gate.first_ready,'ready_frames':gate.ready_frames,'stable_renders':gate.stable_frames,'renders':camera_warmup+1,'physics_advanced_during_camera_warmup':False},indent=2)+chr(10))
        Image.fromarray(current_rgb.astype(np.uint8)).save(out/'camera_warmup_global.png')
        print('All camera render products ready after',camera_warmup+1,'renders',flush=True)
    actual_dt=float(np.float32(world.get_physics_dt()));start_time=world.current_time;start_step=world.current_time_step_index
    if abs(actual_dt-float(np.float32(1/240)))>1e-10:raise RuntimeError(f'Actual dt violates 240Hz: {actual_dt}')
    start_callbacks=len(physical_step_dts)
    (out/'clock.json').write_text(json.dumps({'physics_hz':240,'capture_hz':30,'stride':8,'actual_dt_s':actual_dt,'start_time_s':start_time,'start_step':start_step,'warmup_steps':warmup+1,'isaac45_existing_scene_registration_repaired':registration_repaired},indent=2)+'\n')
    raw=out/'capture/raw';raw.mkdir(parents=True);phase_results={};stage_name='capture';previous_render_frame=None
    journal=(out/'commands240hz.jsonl').open('w');frames=(out/'capture/frames.jsonl').open('w')
    def observe(index):
        global previous_render_frame
        t=index/240;obj=object_matrix();tcp=actual_tcp();q=arm.get_joint_positions();rel=np.linalg.inv(tcp)@obj
        frame={'frame':index//8,'step':index,'time_s':index*actual_dt,'nominal_time_s':t,'world_time_s':world.current_time,'phase':phase(t),'joint_names':names,'joint_positions':q.tolist(),'joint_velocities':arm.get_joint_velocities().tolist(),'tcp_world_actual':tcp.tolist(),'tcp_world_fk':kin.fk(q[indices]).tolist(),'tcp_requested':tcp_plan[index].tolist(),'object_world':obj.tolist(),'object_in_tcp':rel.tolist(),'rack_world':usd_matrix('/World/Rack').tolist()}
        if not args.state_only:
            for side,link in [('left','link7'),('right','link8')]:
                offset=np.array([10. if side=='left' else 20.,0,0]);m=obj.copy();m[:3,3]+=offset
                stage.GetPrimAtPath('/World/Optical_'+side+'/Vial').GetAttribute('xformOp:transform').Set(Gf.Matrix4d(m.T.tolist()))
                cm=usd_matrix('/World/Robot/'+link+'/OpticalFrame/Camera');rq=Rotation.from_matrix(cm[:3,:3]).as_quat();optical[side].set_world_pose(cm[:3,3]+offset,np.r_[rq[3],rq[:3]],camera_axes='usd')
            world.render()
            path=raw/f'{index//8:06}';path.mkdir()
            render_references={}
            for name,c in {**cameras,**optical}.items():
                reference=c._fabric_time_annotator.get_data()
                render_references[name]=int(reference['referenceTimeNumerator'])
            if len(set(render_references.values()))!=1:raise RuntimeError(f'Modalities returned different rendered frames: {render_references}')
            rendered_frame=next(iter(render_references.values()))
            if previous_render_frame is not None and rendered_frame<=previous_render_frame:raise RuntimeError('Camera render frame did not advance')
            previous_render_frame=rendered_frame
            frame['camera_render_references']=render_references
            for name,c in cameras.items():
                rgb=c.get_rgba()
                if rgb is None or rgb.size==0:raise RuntimeError('Empty RGB '+name)
                Image.fromarray(rgb[:,:,:3].astype(np.uint8)).save(path/f'{name}.png')
            for side,link in [('left','link7'),('right','link8')]:
                # Isaac 4.5 get_depth() reads the NEW_FRAME callback cache;
                # it can lag a render after moving an isolated camera. Read
                # the attached annotator directly, like Camera.get_rgba().
                depth=optical[side]._custom_annotators['distance_to_image_plane'].get_data()
                if depth is None:raise RuntimeError('Empty optical depth '+side)
                depth=np.asarray(depth).copy();depth[(depth<=0)|(~np.isfinite(depth))]=np.inf
                if index==0 and np.isfinite(depth).any():raise RuntimeError(f'{side} initial optical view unexpectedly sees geometry; reject stale/misaligned depth')
                np.savez_compressed(path/f'{side}_optical.npz',depth=depth,object_world=obj,camera_world=usd_matrix('/World/Robot/'+link+'/OpticalFrame/Camera'))
        observations.append(frame);frames.write(json.dumps(frame)+'\n');frames.flush()
    def calibrate():
        window=[f for f in observations if 11<=f['nominal_time_s']<=12]
        matrices=np.array([f['object_in_tcp'] for f in window]);trans=np.linalg.norm(matrices[:,:3,3]-matrices[-1,:3,3],axis=1).max();angles=max(np.linalg.norm(Rotation.from_matrix(m[:3,:3].T@matrices[-1,:3,:3]).as_rotvec()) for m in matrices)
        obj=object_matrix()
        if obj[2,3]<.06:raise RuntimeError(f't12 object not lifted: bottom {obj[2,3]:.4f}m')
        if trans>.002 or angles>np.deg2rad(3):raise RuntimeError(f't12 unstable grasp {trans}m {angles}rad')
        grip=np.linalg.inv(actual_tcp())@obj
        nominal_grip=np.linalg.inv(nominal_pose(3,config['initial_xy_m'],config['goal_support_world_m']))@np.array([[1,0,0,config['initial_xy_m'][0]],[0,1,0,config['initial_xy_m'][1]],[0,0,1,0],[0,0,0,1]])
        corrected=[];q=arm.get_joint_positions()[indices]
        for k in range(2880,6361):
            n=nominal_pose(k/240,config['initial_xy_m'],config['goal_support_world_m']);objgoal=n@nominal_grip;target=objgoal@np.linalg.inv(grip);w=smooth((k/240-12)/3)
            if k==3600:
                delta=np.linalg.norm(target[:3,3]-n[:3,3]);angle=np.linalg.norm(Rotation.from_matrix(n[:3,:3].T@target[:3,:3]).as_rotvec())
                if delta>.01 or angle>np.deg2rad(10):raise RuntimeError('Grasp correction outside new diagnostic envelope')
            pose=n.copy();pose[:3,3]=(1-w)*n[:3,3]+w*target[:3,3];pose[:3,:3]=Slerp([0,1],Rotation.from_matrix(np.array([n[:3,:3],target[:3,:3]])))(w*(1-smooth((k/240-23.5)/2))).as_matrix()
            q=kin.ik(pose,q);corrected.append((q.copy(),pose))
        new=np.array([v[0] for v in corrected]);speeds=np.abs(np.diff(new,axis=0))*240
        if np.any(speeds>kin.speed_limits):raise RuntimeError('Calibrated plan violates joint velocity')
        for k,(q,pose) in enumerate(corrected,2880):qs[k]=q;tcp_plan[k]=pose
        info={'object_in_tcp':grip.tolist(),'window_translation_change_m':float(trans),'window_rotation_change_rad':float(angles),'t12_object_bottom_m':float(obj[2,3]),'correction_translation_m':float(delta),'correction_rotation_rad':float(angle),'max_speed_rad_s':speeds.max(0).tolist(),'diagnostic_envelope_translation_m':.01,'diagnostic_envelope_angle_deg':10,'withdrawal_orientation_release':{'begin_s':23.5,'end_s':25.5,'method':'quintic removal of grasp orientation correction after opening and initial retreat'},'ik_recovery_events':[]}
        (out/'calibration.json').write_text(json.dumps(info,indent=2)+'\n');np.savez_compressed(out/'calibrated_plan.npz',q=qs,tcp=tcp_plan)
        return info
    observe(0)
    total_commands=2880 if args.grasp_probe else 6360
    for i in range(total_commands):
        target=command(qs[i+1],gaps[i+1]);issue_time=world.current_time;issue_step=world.current_time_step_index
        arm.apply_action(ArticulationAction(joint_positions=target));world.step(render=False);sync_usd();issued+=1
        if abs(world.get_physics_dt()-1/240)>1e-8:raise RuntimeError('Physics dt changed during episode')
        if len(physical_step_dts)!=start_callbacks+i+1 or abs(physical_step_dts[-1]-actual_dt)>1e-10:raise RuntimeError('Actual PhysX step callback violates frequency/count contract')
        if world.current_time_step_index!=start_step+i+1:raise RuntimeError('Physics step count mismatch')
        expected=start_time+(i+1)*actual_dt
        if abs(world.current_time-expected)>max(1e-7,abs(expected)*2e-7):raise RuntimeError(f'Clock mismatch {world.current_time} vs {expected}')
        journal.write(json.dumps({'command':i,'issue_time_s':issue_time,'issue_step':issue_step,'end_time_s':world.current_time,'end_step':world.current_time_step_index,'joint_names':names,'joint_targets':target.tolist(),'request_tcp':tcp_plan[i+1].tolist(),'command_fk_tcp':kin.fk(qs[i+1]).tolist(),'actual_tcp_end':actual_tcp().tolist()})+'\n')
        if (i+1)%8==0:observe(i+1)
        t=(i+1)/240
        if (i+1)%240==0:
            obj=object_matrix();print(f't={t:.0f}s phase={phase(t)} bottle_bottom={obj[2,3]:.5f}m',flush=True)
            if t==8 and obj[2,3]<.005:raise RuntimeError(f'Test lift failed: actual bottle bottom {obj[2,3]:.6f}m')
            if t==10 and obj[2,3]<.06:raise RuntimeError(f'Full lift failed: actual bottle bottom {obj[2,3]:.6f}m')
            if t==12 and not args.grasp_probe:calibration=calibrate()
    journal.flush();frames.flush();journal.close();frames.close()
    (out/'physics_step_evidence.json').write_text(json.dumps({'callbacks_during_capture':len(physical_step_dts)-start_callbacks,'dt_min_s':min(physical_step_dts[start_callbacks:]),'dt_max_s':max(physical_step_dts[start_callbacks:]),'actual_duration_s':world.current_time-start_time,'physics_scene':'/World/Physics'},indent=2)+'\n')
    if args.grasp_probe:
        probe_frames=[f for f in observations if 6.9<=f['nominal_time_s']<=12]
        rels=np.array([f['object_in_tcp'] for f in probe_frames]);p0=rels[0,:3,3];changes=np.linalg.norm(rels[:,:3,3]-p0,axis=1)
        probe_result={'profile':grip_profile,'max_relative_translation_change_m':float(changes.max()),
                      'downward_slip_m':float(rels[:,2,3].max()-rels[0,2,3]),
                      't12_relative_translation_change_m':float(np.linalg.norm(rels[-1,:3,3]-p0)),
                      't12_bottle_bottom_m':float(observations[-1]['object_world'][2][3]),
                      'physics_frequency_hz':240,'clock_complete':issued==2880 and len(observations)==361}
        (out/'grasp_probe_result.json').write_text(json.dumps(probe_result,indent=2)+'\n')
        result.update(status='grasp_probe_completed',task_success=False,grasp_probe=probe_result)
    else:
        final=[f for f in observations if f['nominal_time_s']>=25.5];objects=np.array([f['object_world'] for f in final]);goal=np.array(config['goal_support_world_m']);xyerr=np.linalg.norm(objects[:,:2,3]-goal[:2],axis=1);zerr=np.abs(objects[:,2,3]-goal[2]);tilt=np.arccos(np.clip(objects[:,2,2],-1,1));movement=np.ptp(objects[:,:3,3],axis=0)
        checks={'initial_identity':True,'lift_verified':calibration is not None,'final_xy_under_0_45mm':bool(xyerr.max()<.00045),'final_height_under_2mm':bool(zerr.max()<.002),'final_tilt_under_5deg':bool(tilt.max()<np.deg2rad(5)),'final_motion_under_1mm':bool(movement.max()<.001),'gripper_open':bool(np.min([abs(f['joint_positions'][names.index('joint7')])+abs(f['joint_positions'][names.index('joint8')]) for f in final])>.025)}
        result.update(status='diagnostic_completed',task_success=all(checks.values()),checks=checks,final_xy_error_max_m=float(xyerr.max()),final_height_error_max_m=float(zerr.max()),final_tilt_max_deg=float(np.rad2deg(tilt.max())))
except BaseException as exc:
    failure={'stage':stage_name,'error':str(exc),'traceback':traceback.format_exc()};(out/'failure.json').write_text(json.dumps(failure,indent=2)+'\n');print(failure['traceback'],flush=True);result.update(status='diagnostic_failed',failure=failure)
finally:
    result.update(commands_issued=issued,observations=len(observations),wall_seconds=time.monotonic()-started,missing_modalities=['global_rgb','wrist_rgb','left_tactile','right_tactile'] if args.state_only else ['left_tactile','right_tactile'],archive_verified=False)
    result['clock_and_state_complete']=issued==6360 and len(observations)==796
    (out/'runtime_result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='failure'}),flush=True)
    if app:app.close()
if failure:
    raise SystemExit(3 if stage_name=='initialization' else 2)
if not args.grasp_probe and not result['task_success']:
    raise SystemExit(2)
