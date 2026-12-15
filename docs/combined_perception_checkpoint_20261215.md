# Combined perception checkpoint (2026-12-15)

## Scope and provenance

- Branch: `control`
- Planning weight source: `5b32c91cba12cc413a431d50642fad768bbef5ae`
- The node is visualization-only. It subscribes to
  `/camera/image/compressed` and publishes
  `/visualization/combined/compressed`.
- It does not publish `/ctrl_cmd`, select a path, set a target speed, or feed
  detections into Behavior Manager, Planning, or Control.
- School-zone and traffic-light weights are archived only; their modules are
  not integrated or enabled.

## Preserved weights

| Path | SHA-256 |
| --- | --- |
| `/workspace/yolo26n.pt` | `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef` |
| `/workspace/models/sign_cone_v3/best.pt` | `f8ef294d1c91c6bc0d6482c0395f1ddc80110bd4ac8bef9d2853f6c497068bf4` |
| `/workspace/runs/school_zone/school_zone_v1/weights/best.pt` | `417742bd94f34b00e4b1b11fc57b1e1d23d46d220613096fb19f86d7381bee60` |
| `/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt` | `3948e9e0d58f4d5fa717b95bb7f472aed7c2b6636baa96e5407eeca78e6008b8` |

## Recreate the local GPU environment

The local environment is intentionally excluded from Git. The verified host
was an RTX 3070 Laptop GPU with an NVIDIA 580.196.07 driver.

```bash
python3 -m pip install --target /workspace/local_data/venvs/_bootstrap virtualenv
PYTHONPATH=/workspace/local_data/venvs/_bootstrap \
  python3 -m virtualenv --clear --system-site-packages \
  /workspace/local_data/venvs/combined

/workspace/local_data/venvs/combined/bin/python -m pip install 'setuptools<80'
/workspace/local_data/venvs/combined/bin/python -m pip install \
  --index-url https://download.pytorch.org/whl/cu128 \
  'torch==2.11.0+cu128' 'torchvision==0.26.0+cu128'
/workspace/local_data/venvs/combined/bin/python -m pip install \
  'numpy==1.24.4' 'opencv-python==4.11.0.86' \
  'ultralytics==8.4.208'
```

Verified versions: Python 3.10, PyTorch `2.11.0+cu128`, torchvision
`0.26.0+cu128`, CUDA runtime 12.8, NumPy `1.24.4`, OpenCV `4.11.0`, and
Ultralytics `8.4.208`. `pip check` also reports the inherited host-only
`pygobject` -> `pycairo` omission; Combined does not import either package.

## Run again

```bash
cd /workspace
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export YOLO_CONFIG_DIR=/workspace/local_data/ultralytics_config
source /workspace/local_data/venvs/combined/bin/activate
python /workspace/local_data/combined_object_visualizer.py
```

On the Ubuntu host only:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rqt_image_view
```

Select `/visualization/combined/compressed` in RQT.

## Unresolved

- RQT compressed-image connection/display behavior is not yet validated.
- End-to-end FPS optimization is not complete. The current node runs two
  sequential 1280-pixel YOLO inferences on a 0.33-second timer.
- No MORAI driving or control integration has been performed for this module.
