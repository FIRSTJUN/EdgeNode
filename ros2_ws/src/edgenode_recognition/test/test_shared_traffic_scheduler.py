from pathlib import Path

from edgenode_recognition.shared_camera_perception import SharedCameraPerception


def test_scheduler_skips_not_due_model_without_starving_due_model():
    worker = object.__new__(SharedCameraPerception)
    worker.construction_enabled = True
    worker.school_enabled = True
    worker.person_enabled = True
    worker.traffic_light_enabled = True
    worker.inference_turn = 0
    worker.model_next_due = {
        'construction': 20., 'school': 20.,
        'person': 10., 'traffic_light': 20.,
    }
    assert worker._scheduled_model(10.) == 'person'
    worker.inference_turn = 3
    worker.model_next_due['traffic_light'] = 10.
    assert worker._scheduled_model(10.) == 'traffic_light'


def test_traffic_launch_is_opt_in_and_uses_one_camera_worker():
    launch = Path(
        '/workspace/ros2_ws/src/edgenode_dynamic_tracking/launch/'
        's4_modular_abc.launch.py').read_text()
    assert "DeclareLaunchArgument('enable_traffic_light', default_value='false')" in launch
    assert launch.count("executable='shared_camera_perception'") == 1
    assert "executable='traffic_light_detector'" not in launch
    assert "'traffic_light_max_fps': 5.0" in launch
