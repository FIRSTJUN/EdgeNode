"""Read-only map association and ground projection. No inferred permissions."""
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from edgenode_planning.map_matcher import MapMatcher, closest_point_on_link, angle_difference_deg
from .person_fusion import validate_calibration


def fresh(stamp, now, timeout=.5):
    return isinstance(stamp,(int,float)) and not isinstance(stamp,bool) and math.isfinite(stamp) and math.isfinite(now) and 0<=now-stamp<=timeout


def valid_until(record,now):
    value=record.get('valid_until_s')
    return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value) and value>=now


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def xy_path(value, minimum=2):
    p=np.asarray(value,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not minimum<=len(p)<=10000 or not np.isfinite(p).all():
        raise ValueError('INVALID_MAP_PATH')
    if np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)<1e-6):raise ValueError('DUPLICATE_PATH_POINTS')
    return p


def project_boundaries(lane, calibration, plane, ego, now, sides=('left','right')):
    """Candidate ray/plane intersections remain UNCALIBRATED until evidenced.

    validate_calibration reuses the fusion intrinsic/optical convention validator;
    distortion is deliberately unsupported until a matching model is validated.
    """
    result=dict(status='UNCALIBRATED',reason='CALIBRATION_MISSING',boundaries={},geometry_units='METERS',frame_id='map')
    if not calibration or not plane:return result
    try:
        k,optical=validate_calibration(calibration)
        b=np.asarray(calibration['base_from_camera'],float).reshape(4,4)
        if not np.isfinite(b).all() or not np.allclose(b[3],[0,0,0,1]) or not np.allclose(b[:3,:3].T@b[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(b[:3,:3]),1):raise ValueError('INVALID_EXTRINSICS')
        if lane.get('image_size')!=[calibration['image_width'],calibration['image_height']] or lane.get('image_frame_id')!=calibration['camera_frame']:raise ValueError('CAMERA_FRAME_OR_SIZE_MISMATCH')
        n=np.asarray(plane['normal'],float);offset=float(plane['offset_m'])
        if n.shape!=(3,) or not np.isfinite(n).all() or not math.isfinite(offset) or abs(np.linalg.norm(n)-1)>.001 or n[2]<.9:raise ValueError('INVALID_GROUND_PLANE')
        if not fresh(lane.get('source_stamp_s'),now) or not lane.get('fresh'):raise ValueError('STALE_LANE')
        if not fresh(plane.get('stamp_s'),now) or abs(plane['stamp_s']-lane['source_stamp_s'])>.1:raise ValueError('GROUND_CAMERA_TIME_SKEW')
        verified=(calibration.get('verified') is True and bool(calibration.get('evidence')) and plane.get('verified') is True and bool(plane.get('evidence')) and calibration.get('valid_until_s',0)>=now)
        # b maps camera simulator axes into base; optical maps camera into optical.
        rotation=b[:3,:3]@optical.T;t=b[:3,3]
        c,s=math.cos(ego[2]),math.sin(ego[2]);map_rotation=np.array([[c,-s],[s,c]])
        for side in sides:
            boundary=lane.get(side)
            if not boundary or not boundary.get('observed'):continue
            pixels=np.asarray(boundary.get('points_px',[]),float)
            if pixels.ndim!=2 or pixels.shape[1]!=2 or not 2<=len(pixels)<=256:raise ValueError('INVALID_PIXEL_SUPPORT')
            if not np.isfinite(pixels).all() or np.any(pixels[:,0]<0) or np.any(pixels[:,0]>=calibration['image_width']) or np.any(pixels[:,1]<0) or np.any(pixels[:,1]>=calibration['image_height']):raise ValueError('PIXEL_OUTSIDE_IMAGE')
            rays=(rotation@np.linalg.solve(k,np.c_[pixels,np.ones(len(pixels))].T)).T
            denom=rays@n;distance=-(n@t+offset)/np.where(abs(denom)>.02,denom,np.nan)
            good=np.isfinite(distance)&(distance>0)&(distance<40)
            points=t+rays[good]*distance[good,None]
            points=points[(points[:,0]>0)&(points[:,0]<40)&(abs(points[:,1])<15)]
            if len(points)<5:raise ValueError('GROUND_INTERSECTION_SUPPORT')
            mapped=points[:,:2]@map_rotation.T+np.asarray(ego[:2])
            result['boundaries'][side]=dict(observed=True,candidate_base_points_m=points.tolist(),map_points_m=mapped.tolist() if verified else [],verified=verified)
        if len(result['boundaries'])!=len(sides):raise ValueError('OBSERVED_BOUNDARIES_REQUIRED')
        result.update(status='VERIFIED' if verified else 'UNCALIBRATED',reason='EVIDENCED_RAY_PLANE' if verified else 'CALIBRATION_OR_GROUND_EVIDENCE_UNVERIFIED')
    except (ValueError,KeyError,TypeError,np.linalg.LinAlgError) as exc:
        result.update(status='UNCALIBRATED',reason=str(exc),boundaries={})
    return result


def boundary_residual(points,boundary):
    points=xy_path(points,5);boundary=xy_path(boundary)
    vec=np.diff(boundary,axis=0);d=[]
    for point in points:
        delta=point-boundary[:-1]
        u=np.clip(np.sum(delta*vec,axis=1)/np.sum(vec*vec,axis=1),0,1)
        d.append(float(np.min(np.linalg.norm(delta-u[:,None]*vec,axis=1))))
    return max(d)


def project_lane_candidates(lane,calibration,plane,ego,now):
    """Reuse filtered OpenCV fits, including unselected third/fourth boundaries."""
    projected=[]
    for index,c in enumerate(lane.get('candidate_decisions',[])[:12]):
        try:
            if not .6<=c.get('quality',0)<=1:continue
            fit=np.asarray(c['fit'],float);lo,hi=c['support_y'];w,h=lane['image_size']
            if fit.shape!=(3,) or not np.isfinite(fit).all() or not 0<=lo<hi<h or hi-lo<h*.1:continue
            yy=np.linspace(lo,hi,32);xx=np.polyval(fit,yy)
            points=[[float(x),float(y)] for x,y in zip(xx,yy) if 0<=x<w]
            hypothesis=dict(lane,left=dict(observed=True,points_px=points))
            result=project_boundaries(hypothesis,calibration,plane,ego,now,sides=('left',))
            if result['status']=='VERIFIED':projected.append(dict(candidate_id=index,map_points_m=result['boundaries']['left']['map_points_m']))
        except (ValueError,KeyError,TypeError):continue
    return projected


class LaneMapContext:
    def __init__(self,map_dir):
        root=Path(map_dir)
        self.matcher=MapMatcher(str(root))
        self.map_hash=hashlib.sha256((root/'link_set.json').read_bytes()).hexdigest()
        self.global_info=json.loads((root/'global_info.json').read_text())

    def resolve(self,ego,lane,projection,evidence,now):
        match=self.matcher.match(ego[0],ego[1],math.degrees(ego[2]))
        out=dict(status='UNKNOWN',current_lane_id=None,candidate_current_link_id=None,neighbors={},reasons=[],map_hash=self.map_hash)
        if match is None:out['reasons'].append('MAP_MATCH_MISSING');return out
        out['candidate_current_link_id']=match['link_id'];out['match']=match
        eligible=[]
        for link in self.matcher.links:
            if self.matcher.bbox_candidate(*ego[:2],link['_bbox']):
                distance,heading=closest_point_on_link(*ego[:2],link)
                if angle_difference_deg(heading,math.degrees(ego[2]))<=20:eligible.append((distance,link['idx']))
        eligible.sort()
        if len(eligible)>1 and eligible[1][0]-eligible[0][0]<.5:out['reasons'].append('AMBIGUOUS_MAP_MATCH')
        if match['distance']>1 or match['heading_diff']>20:out['reasons'].append('MAP_MATCH_RESIDUAL')
        if evidence.get('map_hash')!=self.map_hash or evidence.get('alignment_verified') is not True or not evidence.get('evidence') or not valid_until(evidence,now):out['reasons'].append('MAP_ALIGNMENT_UNVERIFIED')
        if projection['status']!='VERIFIED':out['reasons'].append('UNCALIBRATED')
        if lane.get('lane_status')!='CONFIRMED_PIXEL_PAIR' or lane.get('confidence',0)<.6:out['reasons'].append('LANE_OBSERVATION_UNKNOWN')
        current=self.matcher.links_by_id[match['link_id']]
        corridors=evidence.get('corridors',{})
        def consistent(link_id,observation):
            corridor=corridors.get(link_id,{})
            if corridor.get('verified') is not True or not corridor.get('evidence') or corridor.get('frame_id')!='map':return False
            # Compare each side to its reviewed boundary, not a synthetic width.
            try:
                for side in ('left','right'):
                    points=observation['boundaries'][side]['map_points_m']
                    if boundary_residual(points,corridor[side+'_boundary_m'])>.6:return False
                return True
            except (KeyError,ValueError,TypeError):return False
        if not consistent(current['idx'],projection):out['reasons'].append('MAP_CAMERA_BOUNDARY_MISMATCH_OR_MISSING')
        if not out['reasons']:out.update(status='VERIFIED',current_lane_id=current['idx'])
        for side,key,back in [('left','left_lane_change_dst_link_idx','right_lane_change_dst_link_idx'),('right','right_lane_change_dst_link_idx','left_lane_change_dst_link_idx')]:
            link_id=current.get(key);neighbor=self.matcher.links_by_id.get(link_id)
            entry=dict(lane_id=link_id,status='UNKNOWN',permission='UNKNOWN',reasons=[])
            if not neighbor:entry['reasons'].append('NO_ADJACENT_LINK')
            else:
                dist,heading=closest_point_on_link(*ego[:2],neighbor)
                vertices=xy_path([p[:2] for p in neighbor['points']]);vectors=np.diff(vertices,axis=0)
                u=np.clip(np.sum((np.asarray(ego[:2])-vertices[:-1])*vectors,axis=1)/np.sum(vectors*vectors,axis=1),0,1)
                closest=vertices[:-1]+u[:,None]*vectors
                closest=closest[int(np.argmin(np.linalg.norm(closest-ego[:2],axis=1)))]
                angle=math.radians(match['link_heading']);lateral=float((closest-ego[:2])@np.array([-math.sin(angle),math.cos(angle)]))
                if (side=='left' and lateral<2.5) or (side=='right' and lateral>-2.5):entry['reasons'].append('ADJACENT_SIDE_MISMATCH')
                if neighbor.get(back)!=current['idx']:entry['reasons'].append('NONRECIPROCAL_ADJACENCY')
                if angle_difference_deg(heading,match['link_heading'])>20 or not 2.5<=dist<=6.5:entry['reasons'].append('ADJACENT_DIRECTION_OR_DISTANCE')
                obs=lane.get('adjacent_projections',{}).get(side,{})
                if obs.get('status')!='VERIFIED' or not fresh(obs.get('stamp_s'),now) or not consistent(link_id,obs):entry['reasons'].append('ADJACENT_CAMERA_OBSERVATION_MISSING_OR_MISMATCH')
                entry['center_path_m']=[p[:2] for p in neighbor['points']]
                if out['status']=='VERIFIED' and not entry['reasons']:entry['status']='VERIFIED'
                # Topology never grants permission. Regional permission is checked
                # again against the actual full candidate footprint in the policy.
                perms=evidence.get('permissions',[])
                if any(p.get('from_lane')==current['idx'] and p.get('to_lane')==link_id and p.get('allowed') is True and p.get('verified') is True and p.get('evidence') and p.get('valid_until_s',0)>=now for p in perms):entry['permission']='EVIDENCED_REGION_REQUIRED'
                else:entry['reasons'].append('LANE_CHANGE_PERMISSION_UNKNOWN')
            out['neighbors'][side]=entry
        return out


    def associate_adjacent_candidates(self,context,candidates,evidence,stamp):
        """Map observed extra boundaries; never synthesize an unseen lane edge."""
        if context.get('status')!='VERIFIED':return {}
        associations={}
        for side,neighbor in context.get('neighbors',{}).items():
            corridor=evidence.get('corridors',{}).get(neighbor.get('lane_id'),{})
            if corridor.get('verified') is not True or not corridor.get('evidence') or corridor.get('frame_id')!='map':continue
            try:
                alternatives=[]
                for left in candidates:
                    dl=boundary_residual(left['map_points_m'],corridor['left_boundary_m'])
                    if dl>.6:continue
                    for right in candidates:
                        if left['candidate_id']==right['candidate_id']:continue
                        dr=boundary_residual(right['map_points_m'],corridor['right_boundary_m'])
                        if dr<=.6:alternatives.append((dl+dr,left,right))
                if not alternatives:continue
                _,left,right=min(alternatives,key=lambda x:x[0])
                associations[side]=dict(status='VERIFIED',stamp_s=stamp,boundaries={key:dict(observed=True,verified=True,map_points_m=c['map_points_m'],candidate_id=c['candidate_id']) for key,c in [('left',left),('right',right)]})
            except (ValueError,KeyError,TypeError):continue
        return associations
