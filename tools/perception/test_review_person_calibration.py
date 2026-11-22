"""Offline diagnostics never invent precision/recall or change calibration flags."""
import importlib.util
import json
from pathlib import Path
import numpy as np

spec=importlib.util.spec_from_file_location('review_person_calibration',Path(__file__).with_name('review_person_calibration.py'))
review=importlib.util.module_from_spec(spec);spec.loader.exec_module(review)


def test_cached_confidence_comparison_cannot_recover_unrecorded_boxes():
    box=lambda x,c:dict(class_id=0,class_name='person',box_xyxy=[x,0,x+10,20],confidence=c)
    frames=[dict(detections=[box(10,.7),box(10.1,.4),box(30,.6)]),dict(detections=[])]
    rows=review.comparison(frames,confidences=(.35,),thresholds=(0.,.5))
    assert rows[0]['count_distribution']=={'0':1,'3':1}
    assert rows[1]['count_distribution']=={'0':1,'2':1}
    assert all(x['precision'] is None and x['recall'] is None for x in rows)


def test_big_endian_cloud_capture_with_row_padding(tmp_path):
    dtype=np.dtype(dict(names=['x','y','z'],formats=['>f4']*3,offsets=[0,4,8],itemsize=16))
    raw=np.zeros(40,dtype=np.uint8)
    data=np.ndarray((2,1),dtype=dtype,buffer=raw,strides=(20,16))
    for name,value in zip(('x','y','z'),(1.,2.,3.)):data[name]=value
    metadata=dict(width=1,height=2,point_step=16,row_step=20,bigendian=True,
                  fields=[dict(name=n,offset=o,datatype=7,count=1) for n,o in zip(('x','y','z'),(0,4,8))],header={})
    path=tmp_path/'cloud.npz';np.savez_compressed(path,data=raw,metadata=json.dumps(metadata))
    points,_=review.cloud_capture(path)
    np.testing.assert_allclose(points,[[1,2,3],[1,2,3]])


def test_temporal_statistic_is_not_labeled_accuracy():
    box=lambda x:dict(class_id=0,class_name='person',box_xyxy=[x,0,x+10,20],confidence=.7)
    result=review.temporal_stability([dict(detections=[box(1)]),dict(detections=[box(2)])])
    assert result['center_shift_pixels']['median']==1.
    assert 'not labeled accuracy' in result['interpretation']
