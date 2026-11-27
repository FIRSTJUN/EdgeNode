"""Isolated D trial observer: freeze runtime; Actor truth remains audit-only."""
import hashlib,importlib,json,pathlib,runpy,sys,tarfile,time
import rclpy
from std_msgs.msg import String
from morai_drive import Monitor
from s4_trial_rpc import acknowledged_call
from s4_stage_trial import capture
from edgenode_dynamic_overtake.provenance import implementation_sha256
from s4_d_departure_admission import ready_for_scene_preparation
from s4_d_fixed_sensor_certificate import verify_fixed_sensor_certificate

def runtime():
    data=capture()
    for name in ['edgenode_dynamic_tracking','edgenode_dynamic_overtake']:
        module=importlib.import_module(name);root=pathlib.Path(module.__file__).parent
        data['modules'][name]=dict(module_path=str(module.__file__),files={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(root.glob('*.py'))})
    import os
    from s4_d_socket_audit import udp_memory,process_sockets
    from s4_d_transport_profiles import expected_profile
    requested=os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')or None;profile=pathlib.Path(requested)if requested else None
    fallback_requested=os.environ.get('EDGENODE_D_FALLBACK_DDS_PROFILE')or None
    fallback_profile=pathlib.Path(fallback_requested)if fallback_requested else None
    required_receive_bytes=None
    if profile is not None:
        from xml.etree import ElementTree
        requested_size=ElementTree.parse(profile).find('.//{*}listenSocketBufferSize')
        if requested_size is None:raise RuntimeError('D DDS receive profile has no explicit capacity')
        required_receive_bytes=2*int(requested_size.text) # Linux SO_RCVBUF accounting.
    memory=udp_memory();processes=[]
    for process in data['processes']:
        if not any('/install/edgenode_dynamic_overtake/' in arg for arg in process['argv']):continue
        environment=dict(item.split('=',1)for item in pathlib.Path('/proc',str(process['pid']),'environ').read_bytes().decode().split('\0')if '='in item)
        actual=environment.get('FASTRTPS_DEFAULT_PROFILES_FILE')or None
        expected=expected_profile(process['argv'],requested,fallback_requested)
        if actual!=expected:raise RuntimeError('D process DDS profile differs from explicit role profile')
        required_for_process=required_receive_bytes
        if expected and expected!=requested:
            size=ElementTree.parse(expected).find('.//{*}listenSocketBufferSize')
            if size is None:raise RuntimeError('D fallback DDS profile has no explicit receive capacity')
            required_for_process=2*int(size.text)
        sockets=process_sockets(process['pid'],memory)
        from s4_d_interface_guard import verify_process_ipv4
        address_proof=verify_process_ipv4(process['pid'])
        if required_for_process is not None and not any(row['receive_bytes']>=required_for_process for row in sockets):raise RuntimeError('D process has no verified requested DDS receive socket capacity')
        processes.append(dict(pid=process['pid'],profile=actual,expected_role_profile=expected,sockets=sockets,interface_binding_proof=address_proof))
    data['d_transport']=dict(profile=requested,profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest()if profile else None,fallback_profile=fallback_requested,fallback_profile_sha256=hashlib.sha256(fallback_profile.read_bytes()).hexdigest()if fallback_profile else None,processes=processes,kernel_rmem_max=int(pathlib.Path('/proc/sys/net/core/rmem_max').read_text()),kernel_rmem_default=int(pathlib.Path('/proc/sys/net/core/rmem_default').read_text()))
    return data

def main():
    output=pathlib.Path(sys.argv[sys.argv.index('--output')+1]);assert not output.exists()
    alternate_goal=None
    for i,arg in enumerate(sys.argv):
        if arg=='--alternate-goal-node' and i+1<len(sys.argv):alternate_goal=sys.argv[i+1]
        elif arg.startswith('--alternate-goal-node='):alternate_goal=arg.split('=',1)[1]
    from edgenode_dynamic_overtake.fixed_sensor_calibration import SNAPSHOT_SHA256
    transform_guard=verify_fixed_sensor_certificate()
    proof=json.loads(pathlib.Path('/workspace/config/s4_d/fixed_sensor_alignment_evidence_d57.json').read_text())
    assert proof['qualified'] and proof['sensor_snapshot_sha256']==SNAPSHOT_SHA256,'User-fixed sensor coordinate verification is required before any D driving'
    rclpy.init();n=Monitor(reliable_supervision=True);n.create_subscription(String,'/dynamic_tracking/tracks',lambda m:n.receive('/dynamic_tracking/tracks',m),1);n.create_subscription(String,'/planning/phase_d_runtime',lambda m:n.receive('/planning/phase_d_runtime',m),1)
    try:
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            n.spin(.1)
            if (n.stopped() and ready_for_scene_preparation(n.values,
                    prepare_before_spawn='--prepare-before-spawn'in sys.argv,
                    alternate_goal_node=alternate_goal)
                    and n.values.get('/planning/phase_d_runtime',{}).get('implementation_sha256')==implementation_sha256()):break
        else:raise RuntimeError('D stopped/source-ready admission failed')
        assert n.parameters()['enable_drive'] is False and n.count_publishers('/ctrl_cmd')==1
        assert n.values['/planning/phase_d_runtime']['implementation_sha256']==implementation_sha256()
        rear=n.values['/planning/phase_d_runtime']['rear_sensing']
        assert rear['fixed_sensor_snapshot_sha256']==SNAPSHOT_SHA256 and rear['auxiliary_ready'] and not rear['fixed_sensor_faults']
        admission=n.snapshot();admission['fixed_sensor_transform_guard']=transform_guard
        (output.parent/(output.name+'-admission.json')).write_text(json.dumps(admission,indent=2))
    finally:n.destroy_node();rclpy.shutdown()
    import os
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    # Use the B observer's exact startup-mission reference reconstruction.
    rclpy.init();q=Monitor(reliable_supervision=True)
    try:
        q.spin(1.);names=['phase_b_normal_tracking_clearance_enabled','surveyed_road_file','surveyed_road_sha256','avoidance_max_front_steer_normalized','avoidance_max_wheel_angle_rad','avoidance_wheelbase_m','route_start_link_id','route_node_ids']
        values=list(map(parameter_value_to_python,q.call(q.getter,GetParameters.Request(names=names)).values));a=dict(zip(names,values));import math
        os.environ['EDGENODE_B_REFERENCE_VERIFICATION']=json.dumps(dict(enabled=a[names[0]],road_file=a[names[1]],road_sha256=a[names[2]],steering_curvature_limit=math.tan(a[names[3]]*a[names[4]])/a[names[5]],warm_start_link_id=a[names[6]],warm_node_ids=a[names[7]]))
    finally:q.destroy_node();rclpy.shutdown()
    from s4_b_route_verification import install
    install()
    before=runtime();(output.parent/(output.name+'-runtime-before.json')).write_text(json.dumps(before,indent=2))
    Monitor.call=acknowledged_call
    code=0
    try:runpy.run_path(str(pathlib.Path(__file__).with_name('s4_d_morai_overtake_trial.py')),run_name='__main__')
    except SystemExit as error:code=int(error.code or 0)
    finally:
        after=runtime();same=before['modules']==after['modules'] and before['d_transport']['profile_sha256']==after['d_transport']['profile_sha256'] and before['d_transport']['fallback_profile_sha256']==after['d_transport']['fallback_profile_sha256']
        if output.exists():
            (output/'runtime-stage-manifest.json').write_text(json.dumps(dict(stage='D',before=before,after=after,runtime_files_unchanged=same),indent=2))
            with tarfile.open(output/'runtime-d-source.tar.gz','x:gz') as archive:
                for filename in before['modules']['edgenode_dynamic_overtake']['files']:archive.add(filename,arcname='edgenode_dynamic_overtake/'+pathlib.Path(filename).name)
        if not same:raise RuntimeError('runtime source changed during C trial')
    return code

if __name__=='__main__':raise SystemExit(main())
