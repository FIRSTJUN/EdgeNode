import json
import struct
from types import SimpleNamespace

import pytest
from std_msgs.msg import String

from edgenode_dynamic_overtake.cloud_coordinator import CloudCoordinator
from edgenode_dynamic_overtake.rear_cloud_coordinator import ThreeViewCloudSchedule
from edgenode_dynamic_overtake.paired_clouds import CloudPairSchedule


def seed(schedule,source):
    main=bytes(str(source),'ascii');roof=dict(source_ns=source,path='original-cdr',sha256='unchanged')
    schedule.add('main',source,main);schedule.add('roof',source,roof)
    return main,roof


def test_complete_original_cdr_dispatch_matches_calibrated_reference():
    reference=CloudPairSchedule();candidate=ThreeViewCloudSchedule()
    seed(reference,1_000_000_000);main,roof=seed(candidate,1_000_000_000)
    assert candidate.take(1_010_000_000)==reference.take(1_010_000_000)==(1_000_000_000,main,roof)


def test_rear_exact_source_ack_is_required_before_advancing():
    schedule=ThreeViewCloudSchedule();seed(schedule,1_000_000_000);schedule.take(1_010_000_000)
    seed(schedule,1_100_000_000)
    for kind in ('main','roof'):schedule.acknowledge(kind,1_000_000_000,True)
    assert schedule.take(1_110_000_000) is None
    schedule.acknowledge('rear',1_000_000_001,True)
    assert schedule.take(1_110_000_000) is None
    schedule.acknowledge('rear',1_000_000_000,False)
    assert schedule.take(1_110_000_000) is None
    schedule.acknowledge('rear',1_000_000_000,True)
    assert schedule.take(1_110_000_000)[0]==1_100_000_000
    assert schedule.timeouts==0


def test_missing_rear_times_out_without_forging_ready_or_reusing_old_raw():
    schedule=ThreeViewCloudSchedule();seed(schedule,1_000_000_000);schedule.take(1_010_000_000)
    for kind in ('main','roof'):schedule.acknowledge(kind,1_000_000_000,True)
    assert schedule.take(1_361_000_000) is None
    assert schedule.timeouts==1
    seed(schedule,1_400_000_000);assert schedule.take(1_410_000_000)[0]==1_400_000_000


@pytest.mark.parametrize('main_subscribers,expected_writes',((0,0),(1,1)))
def test_coordinator_writes_main_cdr_only_for_coordinated_ingress(
        main_subscribers,expected_writes):
    class Publisher:
        def __init__(self,subscribers=0):
            self.subscribers=subscribers;self.messages=[]
        def get_subscription_count(self):return self.subscribers
        def publish(self,message):self.messages.append(json.loads(message.data))
    class Files:
        def __init__(self):self.writes=[]
        def write(self,raw,stamp):
            self.writes.append((raw,stamp))
            return dict(path='main.cdr',source_ns=stamp,bytes=len(raw),sha256='exact')
    source=2_000_000_000;main_pub=Publisher(main_subscribers);roof_pub=Publisher()
    files=Files();node=SimpleNamespace(
        schedule=SimpleNamespace(take=lambda now:(source,b'raw',dict(source_ns=source))),
        files=files,main_pub=main_pub,roof_pub=roof_pub,sent=0,errors=0,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=source)))
    CloudCoordinator.tick(node)
    assert len(files.writes)==expected_writes
    assert len(main_pub.messages)==expected_writes
    assert roof_pub.messages==[dict(source_ns=source)]
    assert node.sent==1 and node.errors==0


def test_coordinator_dispatch_is_event_driven_for_each_pair_state_change():
    class Schedule:
        def __init__(self):self.added=[];self.acks=[]
        def add(self,kind,source,value):self.added.append((kind,source,value))
        def acknowledge(self,kind,source,ready):self.acks.append((kind,source,ready))
    calls=[];schedule=Schedule();node=SimpleNamespace(
        schedule=schedule,errors=0,tick=lambda:calls.append('dispatch'))
    source=2_000_000_003
    raw=b'\x00\x01\x00\x00'+struct.pack('<iI',2,3)
    CloudCoordinator.main(node,raw)
    CloudCoordinator.roof(node,String(data=json.dumps(dict(source_ns=source))))
    CloudCoordinator.ack(node,'roof',String(data=json.dumps(dict(
        status=dict(source_stamp_ns=source,state='READY_EMPTY')))))
    assert [(row[0],row[1]) for row in schedule.added]==[
        ('main',source),('roof',source)]
    assert schedule.acks==[('roof',source,True)]
    assert calls==['dispatch']*3 and node.errors==0
