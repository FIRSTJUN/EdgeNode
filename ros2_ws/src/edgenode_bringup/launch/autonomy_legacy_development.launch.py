"""Single operational entry point; APF proposes paths, existing Control actuates."""
import os
import time
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from edgenode_bringup.safety_shadow import acquire_safety_lock


def preflight(localization, apf, occupancy_topic='/perception/lane_occupancy', require_lane_inputs=True, safety_shadow=False):
    """Refuse an occupied command chain before launching operational nodes."""
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node as ROSNode
    ctx = Context()
    probe = None
    try:
        rclpy.init(args=[], context=ctx)
        probe = ROSNode('autonomy_bringup_preflight', context=ctx)
        # DDS discovery updates the graph independently of executor callbacks.
        # This probe has no subscriptions/timers: do not instantiate rclpy's
        # global executor inside the launch process (Humble compatibility).
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            if not ctx.ok():
                raise RuntimeError('ROS context stopped during graph discovery')
            time.sleep(.05)
        topics = ['/planning/local_path', '/planning/target_speed',
                  '/planning/global_path', '/planning/apf_proposal', '/ctrl_cmd']
        reserved = {'legacy_planning_node', 'legacy_control_node', 'apf_planning_provider', 'crosswalk_detector'}
        if localization:
            topics.append('/localization/odometry')
            reserved.add('localization_node')
        if safety_shadow:
            topics += ['/planning/avoidance_shadow', '/planning/avoidance_input_diagnostics', '/planning/safety_input_status']
            reserved.update(['avoidance_input_diagnostics', 'safety_input_monitor'])
        if apf or safety_shadow:
            topics.append(occupancy_topic)
            reserved.add('lane_occupancy_node')
        if apf and require_lane_inputs:
            topics += ['/perception/person_detections',
                       '/perception/pedestrian_fusion_diagnostics', '/perception/lane_geometry']
            reserved.update(['person_detector_node', 'pedestrian_fusion_shadow_node', 'lane_detection_node', 'lane_occupancy_node'])
        errors = [t + ': publisher already running' for t in topics if probe.count_publishers(t)]
        names = {name for name, namespace in probe.get_node_names_and_namespaces() if namespace == '/'}
        errors += [name + ': node already running' for name in sorted(names & reserved)]
        if not localization and probe.count_publishers('/localization/odometry') != 1:
            errors.append('retained Localization must have exactly one odometry publisher')
        if errors:
            raise RuntimeError('Bringup blocked: ' + '; '.join(errors))
    except Exception as exc:
        raise RuntimeError('Bringup preflight failed; no nodes started: ' + str(exc)) from exc
    finally:
        try:
            if probe is not None:
                probe.destroy_node()
        finally:
            ctx.try_shutdown()


def configure(context):
    arg = lambda key: LaunchConfiguration(key).perform(context)
    mode = arg('planning_mode')
    if mode not in ('normal', 'apf', 'apf_simple', 'apf_lane'):
        raise RuntimeError('planning_mode must be normal, apf, apf_simple or apf_lane')
    value = arg('start_localization').lower()
    if value not in ('true', 'false'):
        raise RuntimeError('start_localization must be true or false')
    localization, apf = value == 'true', mode != 'normal'
    simple = mode in ('apf','apf_simple')
    shadow_value=arg('start_safety_shadow').lower()
    if shadow_value not in ('true','false'):raise RuntimeError('start_safety_shadow must be true or false')
    shadow=shadow_value=='true'
    if not shadow:raise RuntimeError('Enabled safety gate requires start_safety_shadow=true')
    normal_qualification = arg('normal_driving_qualification_path')
    simulation_value=arg('simulation_drive_mode').lower()
    external_value=arg('simulation_external_ctrl_confirmed').lower()
    function_value=arg('morai_function_test_mode').lower()
    if function_value not in ('true','false'):raise RuntimeError('morai_function_test_mode must be true or false')
    functional=function_value=='true'
    overtake_value=arg('morai_overtake_enabled').lower()
    if overtake_value not in ('true','false'):raise RuntimeError('morai_overtake_enabled must be true or false')
    morai_overtake=overtake_value=='true'
    if morai_overtake and not functional:raise RuntimeError('MORAI overtake requires functional mode')
    if simulation_value not in ('true','false') or external_value not in ('true','false'):
        raise RuntimeError('Simulation mode and ExternalCtrl confirmation must be true or false')
    simulation=simulation_value=='true'
    if functional and not simulation:
        raise RuntimeError('MORAI function test requires simulation_drive_mode=true')
    if simulation and (mode!='normal' or external_value!='true'):
        raise RuntimeError('Simulation drive requires normal mode and explicit MORAI ExternalCtrl confirmation')
    normal_speed, normal_duration = None, None
    if mode == 'normal' and not functional:
        try:
            normal_speed = float(arg('normal_drive_speed_cap_kmh'))
            normal_duration = float(arg('normal_drive_duration_s'))
            if not all(math.isfinite(v) and v > 0 for v in (normal_speed, normal_duration)):
                raise ValueError()
        except ValueError:
            raise RuntimeError('Normal drive speed cap and duration must be finite and positive')
        if simulation and (normal_speed>2 or normal_duration>10):
            raise RuntimeError('Simulation drive requires speed <=2 km/h and duration <=10 seconds')
        if normal_qualification:
            # Reuse the existing artifact/measurement validator. A path alone
            # must never create a qualification or a CLEAR observation.
            from edgenode_perception.apf_simple_evidence import load_simple_evidence
            qualification, errors = load_simple_evidence(normal_qualification)
            if errors or not qualification:
                raise RuntimeError('Normal driving qualification rejected: ' + '; '.join(errors))
            if normal_speed/3.6 > qualification['max_ego_speed_mps']:
                raise RuntimeError('Normal drive speed exceeds measured qualification')
    elif normal_qualification and not functional:
        raise RuntimeError('normal_driving_qualification_path is only supported in normal mode')
    preflight(localization, apf, arg('occupancy_topic'), not simple, safety_shadow=shadow)
    if shadow:acquire_safety_lock()
    def cfg(package, filename):
        return os.path.join(get_package_share_directory(package), 'config', filename)
    def node(package, executable, parameters, **kwargs):
        return Node(package=package, executable=executable, name=executable.removeprefix('legacy_'),
                    output='screen', parameters=parameters, **kwargs)
    nodes = [node('edgenode_perception', 'crosswalk_detector',
                  [cfg('edgenode_perception', 'crosswalk.yaml')])]
    if localization:
        nodes.append(node('edgenode_localization', 'legacy_localization_node',
                          [cfg('edgenode_localization', 'localization.yaml')],
                          additional_env={key: '1' for key in ['OPENBLAS_NUM_THREADS',
                                          'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS']}))
    planning = dict(enable_drive=False, control_integration_enabled=True,
                    overtake_execution_enabled=False, apf_integration_enabled=apf,
                    apf_shadow_only=False, apf_provider_name='/apf_planning_provider')
    planning.update(simulation_drive_mode=simulation,
                    simulation_external_ctrl_confirmed=external_value=='true',
                    morai_function_test_mode=functional,morai_overtake_enabled=morai_overtake)
    planning['apf_policy_mode']='apf_simple' if simple else 'apf'
    if mode == 'normal' and not functional:
        planning.update(max_drive_speed_kmh=normal_speed, drive_duration_sec=normal_duration)
    if arg('map_dir'):
        planning['mgeo_dir'] = arg('map_dir')
    nodes += [node('edgenode_planning', 'legacy_planning_node',
                   [cfg('edgenode_planning', 'planning.yaml'), planning]),
              node('edgenode_control', 'legacy_control_node', [cfg('edgenode_control', 'control.yaml')]
                   + ([dict(simulation_drive_mode=True,morai_function_test_mode=functional,morai_overtake_enabled=morai_overtake,path_selection_enabled=False)] if simulation else []))]
    if apf or shadow:
        nodes += [
            node('edgenode_perception', 'lane_occupancy_node',
                 [dict(map_dir=arg('map_dir'), output_topic=arg('occupancy_topic'),
                       simple_evidence_path=arg('simple_evidence_path') if simple else normal_qualification,
                       morai_function_test_mode=functional,
                       simulation_self_filter_config=cfg('edgenode_perception','vehicle_self_filter.candidate.yaml') if functional else '')]),
        ]
    if shadow:
        nodes += [
            node('edgenode_perception', 'avoidance_input_diagnostics',
                [arg('safety_shadow_config'),
                 dict(map_dir=arg('map_dir'),morai_function_test_mode=functional,morai_overtake_enabled=morai_overtake,
                      design_file='/workspace/local_data/sonata_trial_design.json')]
                + ([dict(shadow_npc_preview=True,shadow_partial_overtake_preview=True)] if morai_overtake else [])
                + ([dict(qualification_file=normal_qualification)] if normal_qualification else []),
                remappings=[('/perception/lane_occupancy',arg('occupancy_topic'))]),
            node('edgenode_perception', 'safety_input_monitor', [dict(occupancy_topic=arg('occupancy_topic'))]),
        ]
    if apf:
        if not simple:
            nodes += [
            node('edgenode_perception', 'person_detector_node',
                 [cfg('edgenode_perception', 'person_detector.yaml'), {'model_path': arg('model_path')}]),
            node('edgenode_perception', 'pedestrian_fusion_shadow_node',
                 [arg('fusion_config'),
                  {'camera_calibration_path': arg('camera_calibration_path'),
                   'validation_evidence_path': arg('fusion_evidence_path')}],
                 remappings=[('/planning/local_path', '/planning/reference_local_path')]),
            node('edgenode_perception', 'lane_detection_node',
                 [cfg('edgenode_perception', 'lane_detection.kcity.yaml'), {'enabled': True}]),
            ]
        nodes += [node('edgenode_perception', 'apf_planning_provider',
                 [dict(enabled=True, map_dir=arg('map_dir'), evidence_path=arg('evidence_path'),
                       camera_calibration_path=arg('camera_calibration_path'),
                       policy_mode='apf_simple' if simple else 'apf',
                       simple_evidence_path=arg('simple_evidence_path') if simple else '')],
                 remappings=[('/planning/local_path', '/planning/reference_local_path'),
                             ('/shadow/lane_maneuver/occupancy', arg('occupancy_topic'))]),
        ]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n,
                on_exit=[EmitEvent(event=Shutdown(reason='Autonomy member exited'))])) for n in nodes]
    return handlers + nodes


def generate_launch_description():
    args = dict(planning_mode='normal', start_localization='true', start_safety_shadow='true',
                simulation_drive_mode='false',simulation_external_ctrl_confirmed='false',
                morai_function_test_mode='false',morai_overtake_enabled='false',
                normal_driving_qualification_path='', normal_drive_speed_cap_kmh='2.0',
                normal_drive_duration_s='10.0',
                safety_shadow_config=os.path.join(get_package_share_directory('edgenode_perception'),
                                                  'config', 'avoidance_shadow.yaml'),
                map_dir='/workspace/local_data/kcity_mgeo', model_path='/workspace/yolo26n.pt',
                camera_calibration_path='', fusion_evidence_path='', evidence_path='',
                occupancy_topic='/perception/lane_occupancy',
                simple_evidence_path='/workspace/local_data/apf_simple/reviewed_evidence.json',
                fusion_config=os.path.join(get_package_share_directory('edgenode_perception'),
                                           'config', 'pedestrian_fusion.yaml'))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
                             + [OpaqueFunction(function=configure)])
