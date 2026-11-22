import pytest
from edgenode_perception.scene_metrics import detection_metrics,range_error


def box(a):return dict(class_id=0,box_xyxy=a)
def truth(boxes):return dict(frame_id='actual-image-id',reviewed=True,complete=True,annotation_source='synthetic unit test',boxes=boxes)


def test_counts_duplicates_and_misses_separately():
    labels=[truth([box([0,0,10,10]),box([30,0,40,10])])]
    pred={'actual-image-id':[box([0,0,10,10]),box([0,0,10,10]),box([50,0,60,10])]}
    m=detection_metrics(labels,pred)
    assert (m['tp'],m['fp'],m['fn'])==(1,2,1)
    assert m['precision']==pytest.approx(1/3) and m['recall']==.5 and m['f1']==.4


def test_maximum_one_to_one_assignment_does_not_lose_feasible_match():
    labels=[truth([box([0,0,10,10]),box([4,0,14,10])])]
    m=detection_metrics(labels,{'actual-image-id':[box([1,0,12,10]),box([0,0,8,10])]})
    assert m['tp']==2 and m['fp']==m['fn']==0


def test_no_labels_means_no_accuracy_and_missing_predictions_are_not_empty_frames():
    m=detection_metrics([], {})
    assert m['precision'] is m['recall'] is m['f1'] is None
    with pytest.raises(ValueError):detection_metrics([truth([])],{})
    m=detection_metrics([truth([])],{'actual-image-id':[]})
    assert m['precision'] is m['recall'] is m['f1'] is None


def test_unreviewed_or_duplicate_labels_rejected():
    t=truth([]);t['reviewed']=False
    with pytest.raises(ValueError):detection_metrics([t],{'actual-image-id':[]})
    with pytest.raises(ValueError):detection_metrics([truth([]),truth([])],{'actual-image-id':[]})


def test_range_common_point_and_frame_are_required():
    assert range_error(13.43,dict(status='VERIFIED',range_m=13.44))['absolute_error_m'] is None
    ref=dict(status='VERIFIED',common_point_verified=True,frame='base_link',range_kind='PLANAR_BASE_LINK_XY',units='m',source='synthetic test',point_definition='same point',range_m=10.)
    assert range_error(10.5,ref)['relative_error']==.05
    ref['range_m']=0.
    assert range_error(.5,ref)['relative_error'] is None
    ref['frame']='ObjectInfo'
    assert range_error(.5,ref)['status']=='UNVERIFIED_REFERENCE'
