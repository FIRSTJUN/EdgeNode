"""Diagnostic voxel-to-camera-box associations. Never verifies object identity."""
from time import perf_counter

import numpy as np


RISK_CELLS = ((8, 0, 1), (8, -1, 1), (8, -2, 1), (8, 1, 1), (128, 2, 1), (126, 2, 1))


def associate_voxels(spatial, camera, optical_from_base, intrinsic, *, now_s):
    started = perf_counter()
    report = dict(status='UNOBSERVED', reason='INPUT_UNQUALIFIED', calibration_verified=False,
                  object_identity_verified=False, distance_verified=False,
                  execution_status='EXECUTION_NOT_AUTHORIZED', actuation_enabled=False, camera_associations=[],
                  risk_voxels=[], counts={})
    try:
        stamp = spatial['stamp_s']
        image_stamp = camera['source_stamp_ns']*1e-9
        report.update(lidar_stamp_s=stamp, image_stamp_s=image_stamp, stamp_skew_s=image_stamp-stamp,
                      valid_until_s=min(stamp, image_stamp)+.5)
        if (not all(np.isfinite([now_s, stamp, image_stamp]))
                or not 0 < stamp <= now_s or not 0 < image_stamp <= now_s
                or now_s-min(stamp, image_stamp) > .5):
            raise ValueError('INPUT_STALE_OR_FUTURE')
        if abs(stamp-image_stamp) > .05:
            raise ValueError('SENSOR_TIME_SKEW')
        if camera.get('status') not in ('OK', 'NO_DETECTIONS') or not camera.get('model_connected'):
            raise ValueError('CAMERA_DETECTOR_NOT_READY')
        if spatial.get('tf_status') != 'EXACT_STAMP' or spatial.get('frame_id') != 'base_link':
            raise ValueError('LIDAR_TF_UNQUALIFIED')
        points = np.asarray(spatial['occupied_voxels'], dtype=float).reshape(-1, 3)
        size = spatial['voxel_size_m']
        transform = np.asarray(optical_from_base, dtype=float)
        k = np.asarray(intrinsic, dtype=float)
        if (len(points) > 120000 or transform.shape != (4, 4) or k.shape != (3, 3)
                or not np.isfinite(points).all() or not np.isfinite(transform).all()
                or not np.isfinite(k).all() or not np.isfinite(size) or size <= 0
                or k[0,0] <= 0 or k[1,1] <= 0):
            raise ValueError('INVALID_PROJECTION_INPUT')
        xyz = (points+.5)*size
        optical = xyz@transform[:3,:3].T+transform[:3,3]
        front = optical[:,2] > .1
        pixels = np.full((len(points),2), np.nan)
        uvw = optical[front]@k.T
        pixels[front] = uvw[:,:2]/uvw[:,2,None]
        width, height = camera['image_size']
        visible = front & (pixels[:,0]>=0)&(pixels[:,0]<width)&(pixels[:,1]>=0)&(pixels[:,1]<height)
        camera_covered=np.zeros(len(points),dtype=bool)
        regions=camera.get('evaluated_regions_px',[[0,0,width,height]])
        for a,b,c,d in regions:
            if not 0 <= a < c <= width or not 0 <= b < d <= height:
                raise ValueError('INVALID_CAMERA_EVALUATED_REGION')
            camera_covered |= visible & (pixels[:,0]>=a)&(pixels[:,0]<=c)&(pixels[:,1]>=b)&(pixels[:,1]<=d)
        boxes = camera['detections']
        if len(points)*len(boxes)>3_000_000:
            raise ValueError('ASSOCIATION_INPUT_BUDGET')
        support = np.zeros((len(points),len(boxes)),dtype=bool)
        for index, box in enumerate(boxes):
            a,b,c,d = box['box_xyxy']
            if (not np.isfinite([a,b,c,d,box['confidence']]).all()
                    or not 0 <= a < c <= width or not 0 <= b < d <= height
                    or not 0 <= box['confidence'] <= 1):
                raise ValueError('INVALID_CAMERA_BOX')
            support[:,index] = camera_covered & (pixels[:,0]>=a)&(pixels[:,0]<=c)&(pixels[:,1]>=b)&(pixels[:,1]<=d)
        overlaps = support.sum(axis=1)
        states = np.full(len(points), 'UNOBSERVED',dtype=object)
        states[camera_covered & (overlaps==0)]='LIDAR_ONLY'
        states[overlaps==1]='MATCH_CANDIDATE'
        states[overlaps>1]='AMBIGUOUS'
        report['counts']={name:int(np.sum(states==name)) for name in (
            'MATCH_CANDIDATE','LIDAR_ONLY','AMBIGUOUS','UNOBSERVED')}
        for index,box in enumerate(boxes):
            ids=np.flatnonzero(support[:,index])
            report['camera_associations'].append(dict(detection_index=index,
                class_id=box['class_id'],class_name=box['class_name'],confidence=box['confidence'],
                box_xyxy=box['box_xyxy'],support_voxel_count=len(ids),
                status=('AMBIGUOUS' if np.any(overlaps[ids]>1) else 'MATCH_CANDIDATE') if len(ids) else 'CAMERA_ONLY'))
        for cell in RISK_CELLS:
            ids=np.flatnonzero(np.all(points==cell,axis=1))
            report['risk_voxels'].append(dict(cell=list(cell),observed=bool(len(ids)),
                status=str(states[ids[0]]) if len(ids) else 'UNOBSERVED',
                pixel_uv=pixels[ids[0]].tolist() if len(ids) and np.isfinite(pixels[ids[0]]).all() else None,
                camera_detection_indices=np.flatnonzero(support[ids[0]]).tolist() if len(ids) else [],
                identity='UNKNOWN'))
        report.update(status='CANDIDATE_ASSOCIATIONS', reason='CALIBRATION_AND_MOTION_UNVERIFIED',
                      projection_scope='VOXEL_CENTERS_NOT_OBJECT_EXTENTS',
                      camera_evaluated_regions_px=regions,
                      lidar_track_count=spatial.get('track_count'),
                      camera_inference_ms=camera.get('inference_ms'),
                      observation_coverage='UNKNOWN',occlusion_status='UNKNOWN',
                      dynamic_correspondence='UNKNOWN')
    except (KeyError, ValueError, TypeError, IndexError) as exc:
        report.update(status='UNOBSERVED',reason=str(exc))
    report['association_ms']=(perf_counter()-started)*1000
    return report


def select_source_pair(lidar_history, camera_history, *, now_s, receipt_now):
    """Pick the newest eligible LiDAR source, then its closest image source."""
    eligible_camera = [(camera, received) for camera, received in camera_history
        if camera.get('status') in ('OK', 'NO_DETECTIONS')
        and 0 < camera.get('source_stamp_ns', 0)*1e-9 <= now_s
        and now_s-camera['source_stamp_ns']*1e-9 <= .5
        and 0 <= receipt_now-received <= .5]
    ordered_lidar = sorted(lidar_history,
        key=lambda item: item[0].get('spatial_occupancy', {}).get('stamp_s', 0), reverse=True)
    for packet, received in ordered_lidar:
        spatial = packet.get('spatial_occupancy', {})
        stamp = spatial.get('stamp_s', 0)
        if not (0 < stamp <= now_s and now_s-stamp <= .5 and 0 <= receipt_now-received <= .5):
            continue
        if not eligible_camera:
            continue
        camera, camera_received = min(eligible_camera,
            key=lambda item: abs(item[0]['source_stamp_ns']*1e-9-stamp))
        if abs(camera['source_stamp_ns']*1e-9-stamp) <= .05:
            return (packet, received), (camera, camera_received)
    raise ValueError('NO_FRESH_SOURCE_PAIR_WITHIN_50MS')
