import copy
import math
import pytest
from edgenode_perception.person_postprocess import suppress_duplicates


def detection(box, confidence=.7, cls=0):
    return dict(box_xyxy=box, confidence=confidence,class_id=cls,class_name='person')


def test_duplicate_suppression_preserves_distinct_people_and_raw_input():
    raw=[detection([10,10,20,30],.8),detection([10.2,10,20.2,30],.6),detection([30,10,40,30],.7)]
    before=copy.deepcopy(raw)
    kept,removed=suppress_duplicates(raw,.5)
    assert len(kept)==2 and len(removed)==1
    assert kept[0]['confidence']==.8 and removed[0]['iou']>.9
    assert raw==before


def test_explicit_disabled_nms_and_class_isolation():
    raw=[detection([10,10,20,30]),detection([10,10,20,30],.6)]
    assert len(suppress_duplicates(raw,0)[0])==2
    raw[1]['class_id']=1
    assert len(suppress_duplicates(raw,.5)[0])==2


@pytest.mark.parametrize('threshold',[-.1,1.1,math.nan])
def test_invalid_threshold(threshold):
    with pytest.raises(ValueError):suppress_duplicates([],threshold)


def test_nonfinite_detection_fails_explicitly():
    with pytest.raises(ValueError):suppress_duplicates([detection([0,0,10,20],math.nan)])
