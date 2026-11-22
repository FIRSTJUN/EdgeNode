import math
from types import SimpleNamespace
import pytest
from edgenode_perception.traffic_light_logic import image_state,fresh,detections_from_result


@pytest.mark.parametrize('name,state',[('red','RED'),('yellow','YELLOW'),('green','GREEN'),('green_left','UNKNOWN')])
def test_exact_training_classes_only(name,state):
    assert image_state([dict(class_name=name)])==state


def test_no_detection_and_conflict_are_not_green():
    assert image_state([])=='UNKNOWN'
    assert image_state([dict(class_name='green'),dict(class_name='red')])=='RED'
    assert image_state([dict(class_name='green'),dict(class_name='yellow')])=='YELLOW'


def test_stale_missing_future_and_nan_age_are_invalid():
    assert fresh(1_000_000_000,1_000_000_000,1_200_000_000,.5)
    assert not fresh(0,1,1,.5)
    assert not fresh(1_000_000_000,1_000_000_000,1_600_000_000,.5)
    assert not fresh(2_000_000_000,1_000_000_000,1_200_000_000,.5)
    assert not fresh(1,1,1,math.nan)


def test_nonfinite_confidence_and_invalid_box_are_not_detections():
    def tensor(x):return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:x))
    boxes=SimpleNamespace(xyxy=tensor([[1.,1.,5.,5.],[0.,0.,9.,9.],[5.,5.,2.,2.]]),cls=tensor([0.,1.,2.]),conf=tensor([.9,math.nan,.95]))
    out=detections_from_result(SimpleNamespace(boxes=boxes),{0:'green',1:'red',2:'yellow'},10,10,.4)
    assert len(out)==1 and out[0]['class_name']=='green'
