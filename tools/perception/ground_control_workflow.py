#!/usr/bin/env python3
"""Survey-map catalogue and manually reviewed image/ground correspondences.

Never infers a pixel match, a map registration, a road height or a calibration.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import struct


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_reader():
    path=Path(__file__).resolve().parents[1]/'map_conversion/convert_ngii.py'
    spec=importlib.util.spec_from_file_location('ngii_source_reader',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def read_surface_shapes(path):
    """Read original multipart PolyLineZ/PolygonZ vertices, including source Z."""
    path=Path(path);data=path.read_bytes();index=path.with_suffix('.shx').read_bytes()
    if len(data)<100 or len(index)<100:raise ValueError('TRUNCATED_SHAPE_HEADER')
    kind=struct.unpack_from('<i',data,32)[0]
    if kind not in (13,15):raise ValueError('ONLY_POLYLINEZ_POLYGONZ_SUPPORTED')
    for blob in (data,index):
        if struct.unpack_from('>i',blob)[0]!=9994 or struct.unpack_from('<ii',blob,28)!=(1000,kind):
            raise ValueError('INVALID_SHAPE_HEADER')
        if struct.unpack_from('>i',blob,24)[0]*2!=len(blob):raise ValueError('INVALID_SHAPE_FILE_LENGTH')
    if (len(index)-100)%8:raise ValueError('INVALID_SHAPE_INDEX')
    records=[];pos=100
    while pos<len(data):
        if pos+8>len(data):raise ValueError('TRUNCATED_RECORD')
        number,words=struct.unpack_from('>ii',data,pos);length=words*2
        ipos=100+len(records)*8
        if number!=len(records)+1 or length<44 or pos+8+length>len(data) or ipos+8>len(index):
            raise ValueError('INVALID_SHAPE_RECORD')
        if struct.unpack_from('>ii',index,ipos)!=(pos//2,words):raise ValueError('SHAPE_INDEX_MISMATCH')
        raw=data[pos+8:pos+8+length]
        if struct.unpack_from('<i',raw)[0]!=kind:raise ValueError('NULL_OR_MIXED_SHAPE')
        parts,count=struct.unpack_from('<ii',raw,36)
        xy=44+4*parts;z=xy+16*count+16
        if not 0<parts<=count<=1000000 or z+8*count>len(raw):raise ValueError('INVALID_SHAPE_DIMENSIONS')
        starts=list(struct.unpack_from('<'+'i'*parts,raw,44))
        if starts[0]!=0 or any(a>=b for a,b in zip(starts,starts[1:])) or starts[-1]>=count:
            raise ValueError('INVALID_PART_OFFSETS')
        points=[[*struct.unpack_from('<2d',raw,xy+16*i),struct.unpack_from('<d',raw,z+8*i)[0]] for i in range(count)]
        if not all(math.isfinite(v) and v>-1e38 for point in points for v in point):raise ValueError('INVALID_SOURCE_COORDINATE')
        bounds=starts+[count]
        records.append([points[a:b] for a,b in zip(bounds,bounds[1:])]);pos+=8+length
    if len(index)!=100+8*len(records):raise ValueError('SHAPE_RECORD_COUNT_MISMATCH')
    return kind,records


def catalogue(source,map_info):
    source=Path(source);reader=source_reader();features=[];hashes={};counts={}
    for layer in ('B2_SURFACELINEMARK','B3_SURFACEMARK','C4_SPEEDBUMP'):
        reader.check_crs(source/(layer+'.prj'))
        rows=reader.read_dbf(source/(layer+'.dbf'),'cp949')
        kind,shapes=read_surface_shapes(source/(layer+'.shp'))
        if len(rows)!=len(shapes):raise ValueError('ATTRIBUTE_GEOMETRY_COUNT_MISMATCH')
        seen=set()
        for row,parts in zip(rows,shapes):
            idx=row['ID']
            if not idx or idx in seen:raise ValueError('EMPTY_OR_DUPLICATE_SOURCE_ID')
            seen.add(idx)
            features.append(dict(layer=layer,source_id=idx,shape_type=kind,parts=parts,attributes=row,
                physical_identity_status='REQUIRES_SAME_PHYSICAL_POINT_REVIEW'))
        counts[layer]=len(rows)
        for extension in ('.shp','.shx','.dbf','.prj'):hashes[layer+extension]=digest(source/(layer+extension))
    return dict(schema=1,status='SURVEY_CANDIDATES_ONLY',source_crs='EPSG:32652',source_units='METERS',
        z_datum='SOURCE_ELLIPSOIDAL_HEIGHT_NOT_MORAI_GROUND_Z',source_directory=str(source),
        source_sha256=hashes,counts=counts,features=features,
        existing_planning_origin=map_info['local_origin_in_global'],
        existing_planning_conversion='XY offset subtraction only; original Z retained; NOT verified MORAI registration',
        morai_registration_verified=False,calibration_verified=False)


def landmark(catalogue_data,identifier):
    layer,idx,part,vertex=identifier.split('/')
    part=int(part);vertex=int(vertex)
    feature=next((f for f in catalogue_data['features'] if f['layer']==layer and f['source_id']==idx),None)
    if feature is None or not 0<=part<len(feature['parts']) or not 0<=vertex<len(feature['parts'][part]):
        raise ValueError('UNKNOWN_SOURCE_VERTEX')
    return feature['parts'][part][vertex]


def add_annotation(catalogue_data,bundle,labels,identifier,pixel,meaning,reviewer,pixel_sigma,map_sigma,reviewed):
    landmark(catalogue_data,identifier)
    w,h=bundle['image_size'];u,v=pixel
    if not all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in (u,v,pixel_sigma,map_sigma)) or not (0<=u<w and 0<=v<h and pixel_sigma>0 and map_sigma>0):
        raise ValueError('INVALID_PIXEL_OR_MEASUREMENT_UNCERTAINTY')
    if not meaning.strip() or not reviewer.strip():raise ValueError('PHYSICAL_MEANING_AND_REVIEWER_REQUIRED')
    if labels.get('reference_image_sha256')!=bundle['reference_image_sha256'] or labels.get('reference_stamp_ns')!=bundle['reference_stamp_ns']:
        raise ValueError('WRONG_REFERENCE_IMAGE_OR_TIME')
    if any(p['landmark_id']==identifier for p in labels['points']):raise ValueError('DUPLICATE_REFERENCE_POINT')
    labels['points'].append(dict(landmark_id=identifier,image_px=[u,v],physical_meaning=meaning,
        reviewer=reviewer,pixel_uncertainty_px=pixel_sigma,source_point_uncertainty_m=map_sigma,
        reviewed=reviewed,on_ground=True))
    return labels


def export_controls(cat,bundle,labels,registration,cat_sha):
    import numpy as np
    result=dict(status='UNKNOWN',calibration_verified=False,eligible_for_calibration_validation=False,
        reference_image_sha256=bundle['reference_image_sha256'],reference_stamp_ns=bundle['reference_stamp_ns'],
        image_control_px=[],ground_control_base_m=[],measured_points=[],missing=[])
    if labels.get('reference_image_sha256')!=bundle['reference_image_sha256'] or labels.get('reference_stamp_ns')!=bundle['reference_stamp_ns']:
        raise ValueError('WRONG_REFERENCE_IMAGE_OR_TIME')
    if not (registration.get('verified') is True and registration.get('vertical_alignment_verified') is True
            and registration.get('independent_of_camera_model') is True
            and registration.get('source_crs')==cat['source_crs'] and registration.get('target_frame')=='map'
            and registration.get('evidence_id') and registration.get('catalogue_sha256')==cat_sha
            and registration.get('reference_stamp_ns')==bundle['reference_stamp_ns']
            and registration.get('reference_image_sha256')==bundle['reference_image_sha256']):
        result['missing'].append('VERIFIED_MAP_REGISTRATION_INCLUDING_VERTICAL_DATUM');return result
    sigma=registration.get('registration_uncertainty_m')
    if not isinstance(sigma,(int,float)) or isinstance(sigma,bool) or not math.isfinite(sigma) or sigma<=0:
        raise ValueError('REGISTRATION_UNCERTAINTY_REQUIRED')
    def rigid(t):
        t=np.asarray(t,float)
        if t.shape!=(4,4) or not np.all(np.isfinite(t)) or not np.allclose(t[3],[0,0,0,1]) or not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(t[:3,:3]),1):
            raise ValueError('INVALID_RIGID_REGISTRATION_OR_TF')
        return t
    t=rigid(registration['T_map_source'])
    if bundle.get('T_map_base_at_image') is None:
        result['missing'].append('EXACT_IMAGE_TIME_MAP_BASE_TF');return result
    base_map=np.linalg.inv(rigid(bundle['T_map_base_at_image']));seen=set()
    for row in labels.get('points',[]):
        ident=row['landmark_id']
        if ident in seen:raise ValueError('DUPLICATE_REFERENCE_POINT')
        seen.add(ident)
        if row.get('reviewed') is not True or row.get('on_ground') is not True or not row.get('physical_meaning','').strip() or not row.get('reviewer','').strip():
            result['missing'].append('UNREVIEWED_PHYSICAL_CORRESPONDENCE:'+ident);continue
        # Validate externally authored labels just as strictly as CLI annotations.
        add_annotation(cat,bundle,dict(reference_image_sha256=labels['reference_image_sha256'],reference_stamp_ns=labels['reference_stamp_ns'],points=[]),
            ident,row['image_px'],row['physical_meaning'],row['reviewer'],row['pixel_uncertainty_px'],row['source_point_uncertainty_m'],True)
        source=np.asarray(landmark(cat,ident));mapped=t[:3,:3]@source+t[:3,3];base=base_map[:3,:3]@mapped+base_map[:3,3]
        result['ground_control_base_m'].append(base.tolist());result['image_control_px'].append(row['image_px'])
        result['measured_points'].append(dict(row,source_utm52n_m=source.tolist(),map_m=mapped.tolist(),base_m=base.tolist(),
            registration_evidence_id=registration['evidence_id'],registration_uncertainty_m=sigma))
    if len(result['measured_points'])<6:result['missing'].append('AT_LEAST_SIX_SPATIALLY_DISTRIBUTED_CORRESPONDENCES')
    elif np.linalg.matrix_rank(np.asarray(result['ground_control_base_m'])-np.mean(result['ground_control_base_m'],axis=0))<2:
        result['missing'].append('NONCOLLINEAR_GROUND_REFERENCES')
    elif len({tuple(row['source_utm52n_m']) for row in result['measured_points']})<6:
        result['missing'].append('SIX_DISTINCT_PHYSICAL_SOURCE_VERTICES')
    else:
        uv=np.asarray(result['image_control_px']);w,h=bundle['image_size']
        if np.linalg.matrix_rank(uv-uv.mean(axis=0))<2 or np.ptp(uv[:,0])<w*.15 or np.ptp(uv[:,1])<h*.05:
            result['missing'].append('SPATIALLY_DISTRIBUTED_IMAGE_REFERENCES')
    result['eligible_for_calibration_validation']=not result['missing']
    if not result['missing']:result['status']='MEASURED_CONTROLS_READY_FOR_INDEPENDENT_CALIBRATION_REVIEW'
    result['total_transform_uncertainty_m']=None
    return result


def main():
    ap=argparse.ArgumentParser();sub=ap.add_subparsers(dest='command',required=True)
    p=sub.add_parser('catalogue');p.add_argument('--source',required=True);p.add_argument('--map-info',required=True);p.add_argument('--output',required=True)
    for name in ('label','export'):
        p=sub.add_parser(name);p.add_argument('--catalogue',required=True);p.add_argument('--bundle',required=True);p.add_argument('--labels',required=True)
        if name=='export':p.add_argument('--registration',required=True);p.add_argument('--output',required=True)
        else:
            p.add_argument('--landmark-id',required=True);p.add_argument('--pixel',type=float,nargs=2,required=True)
            p.add_argument('--meaning',required=True);p.add_argument('--reviewer',required=True)
            p.add_argument('--pixel-sigma',type=float,required=True);p.add_argument('--map-sigma',type=float,required=True);p.add_argument('--reviewed',action='store_true')
    a=ap.parse_args()
    if a.command=='catalogue':
        result=catalogue(a.source,json.loads(Path(a.map_info).read_text()))
        with Path(a.output).open('x') as f:json.dump(result,f,indent=2,ensure_ascii=False,allow_nan=False)
        print(json.dumps(dict(counts=result['counts'],vertices=sum(len(p) for f in result['features'] for p in f['parts']),morai_registration_verified=False)));return
    cat=json.loads(Path(a.catalogue).read_text());bundle=json.loads(Path(a.bundle).read_text());labels=json.loads(Path(a.labels).read_text())
    if a.command=='label':
        result=add_annotation(cat,bundle,labels,a.landmark_id,a.pixel,a.meaning,a.reviewer,a.pixel_sigma,a.map_sigma,a.reviewed)
        temp=Path(a.labels+'.tmp');temp.write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False));temp.replace(a.labels)
    else:
        result=export_controls(cat,bundle,labels,json.loads(Path(a.registration).read_text()),digest(a.catalogue))
        with Path(a.output).open('x') as f:json.dump(result,f,indent=2,ensure_ascii=False,allow_nan=False)
        print(json.dumps(dict(status=result['status'],measured_points=len(result['measured_points']),missing=result['missing'])))


if __name__=='__main__':main()
