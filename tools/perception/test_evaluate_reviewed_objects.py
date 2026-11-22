import pytest

from evaluate_reviewed_objects import validated_labels, score_frame


def test_unreviewed_or_different_image_cannot_enable_accuracy_metrics():
    frame=dict(image_id='one',image_sha256='hash',human_verified=False,
               review_complete=False,reviewer='',boxes=[])
    with pytest.raises(ValueError,match='HUMAN_REVIEW'):
        validated_labels({'frames':[frame]},{'one':'hash'})
    frame.update(human_verified=True,review_complete=True,reviewer='SYNTHETIC_TEST_REVIEWER')
    with pytest.raises(ValueError,match='HUMAN_REVIEW'):
        validated_labels({'frames':[frame]},{'one':'different'})
    assert validated_labels({'frames':[frame]},{'one':'hash'})=={'one':[]}


def test_reviewed_truth_matching_is_one_to_one_and_class_aware():
    truth=[dict(category='vehicle',box_xyxy=[10,10,30,30])]
    detections=[dict(class_id=2,confidence=.9,box_xyxy=[10,10,30,30]),
                dict(class_id=2,confidence=.8,box_xyxy=[10,10,30,30]),
                dict(class_id=4,confidence=.7,box_xyxy=[10,10,30,30])]
    assert score_frame(detections,truth)==dict(tp=1,fp=2,fn=0)
    assert score_frame([],truth)==dict(tp=0,fp=0,fn=1)


def test_empty_reviewed_frame_and_unknown_subclass_remain_distinct():
    frame=dict(image_id='empty',image_sha256='hash',human_verified=True,
               review_complete=True,reviewer='SYNTHETIC_TEST_REVIEWER',boxes=[])
    assert validated_labels({'frames':[frame]},{'empty':'hash'})=={'empty':[]}
    truth=[dict(category='vehicle',box_xyxy=[10,10,30,30])]
    result=score_frame([dict(class_id=7,confidence=.8,box_xyxy=[10,10,30,30])],truth,include_details=True)
    assert result['tp']==1 and result['matches'][0]['iou']==1.
    assert result['matches'][0]['truth_vehicle_subclass']=='UNKNOWN'
    truth[0]['vehicle_subclass']='car'
    result=score_frame([dict(class_id=7,confidence=.8,box_xyxy=[10,10,30,30])],truth,include_details=True)
    assert result['matches'][0]['truth_vehicle_subclass']=='car'
    assert result['matches'][0]['predicted_class_id']==7
