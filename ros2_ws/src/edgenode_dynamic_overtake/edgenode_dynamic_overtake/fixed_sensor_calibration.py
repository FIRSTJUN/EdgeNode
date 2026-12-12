"""Read-only extrinsics from the user's immutable five-sensor snapshot.

There is no simulator or sensor mutation client. Old physical sensor profiles
cannot be accepted as the new calibration, even if their file is renamed.
"""
import hashlib,json
from pathlib import Path

SNAPSHOT=Path('/workspace/config/s4_d/user_fixed_sensors_20261120.json')
SNAPSHOT_SHA256='d626c84ab53a4991b5a17317abf2b4815f0e3af81c2f857d2dabaabc537eb4f5'
BODY_BELT_EGO_Z_M=(.21,.71)

def sensor_profiles(filename=SNAPSHOT,expected_sha=SNAPSHOT_SHA256):
    payload=Path(filename).read_bytes()
    if expected_sha!=SNAPSHOT_SHA256 or hashlib.sha256(payload).hexdigest()!=expected_sha:
        raise ValueError('D fixed user sensor snapshot integrity mismatch; no legacy profile fallback')
    value=json.loads(payload);rows={s['m_SensorUniqueID']:s for group in value.values() if isinstance(group,list) for s in group}
    if set(rows)!={1,2,3,4,5}:raise ValueError('D fixed five-sensor inventory mismatch')
    result={}
    for kind,identifier,name,topic,frame,xyz,model in [('main',2,'original_main_lidar','/lidar/points','/map',(1.19,0.,1.11),0),('roof',5,'d_roof_hdl64','/lidar_rear/points','d_roof_lidar',(.431,0.,1.078),3)]:
        row=rows[identifier];position=tuple(float(row['pos'][axis]) for axis in ('x','y','z'));rotation=tuple(float(row['rot'][axis]) for axis in ('roll','pitch','yaw'));native=row['lc']['ros2NativeConfig']
        if position!=xyz or any(rotation) or row['lc']['lidar3DType']!=model or native['Topic']!=topic or native['frameID']!=frame or not native['ROS2MessageOnOff']:
            raise ValueError('D fixed LiDAR installation contract mismatch')
        result[kind]=dict(name=name,sensor_id=identifier,offset_x_m=position[0],offset_y_m=position[1],offset_z_m=position[2],minimum_belt_z=BODY_BELT_EGO_Z_M[0]-position[2],maximum_belt_z=BODY_BELT_EGO_Z_M[1]-position[2],expected_frame_id=frame,topic=topic,fixed_sensor_snapshot_sha256=expected_sha)
    return result
