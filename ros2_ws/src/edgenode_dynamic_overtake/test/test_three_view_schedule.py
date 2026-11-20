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
