from edgenode_dynamic_overtake.rear_cloud_coordinator import PipelinedThreeViewCloudSchedule


def seed(schedule,source,roof_offset=0):
    raw=('original '+str(source)).encode()
    roof=dict(source_ns=source+roof_offset)
    schedule.add('main',source,raw)
    schedule.add('roof',source+roof_offset,roof)
    return raw,roof


def test_slow_rear_does_not_discard_next_original_epoch():
    s=PipelinedThreeViewCloudSchedule();base=100_000_000_000
    seed(s,base);assert s.take(base+100_000_000)[0]==base
    s.acknowledge('main',base,True);s.acknowledge('roof',base,True)
    raw,roof=seed(s,base+107_000_000)
    assert s.take(base+120_000_000)==(base+107_000_000,raw,roof)
    seed(s,base+220_000_000)
    assert s.take(base+230_000_000) is None
    s.acknowledge('rear',base,True)
    assert s.take(base+250_000_000)[0]==base+220_000_000
    assert len(s.flights)==2


def test_pipeline_never_reclocks_stale_or_mismatched_sources():
    s=PipelinedThreeViewCloudSchedule();base=100_000_000_000
    seed(s,base);assert s.take(base+150_000_001) is None
    seed(s,base+200_000_000,20_000_001)
    assert s.take(base+230_000_000) is None
    seed(s,base+400_000_000,20_000_000)
    pair=s.take(base+430_000_000)
    assert pair[0]==base+400_000_000 and pair[2]['source_ns']==base+420_000_000


def test_pipeline_late_or_fault_ack_cannot_complete_another_epoch():
    s=PipelinedThreeViewCloudSchedule();base=100_000_000_000
    seed(s,base);s.take(base+10_000_000)
    seed(s,base+100_000_000);s.take(base+110_000_000)
    s.acknowledge('main',base,False)
    s.acknowledge('rear',base-1,True)
    assert all(not f['done'] for f in s.flights)
    assert s.take(base+360_000_001) is None
    assert s.timeouts==1 and len(s.flights)==1
    s.acknowledge('main',base,True)
    assert not s.flights[0]['done']


def test_pipeline_can_recover_after_all_workers_stall_without_republishing_old_epoch():
    s=PipelinedThreeViewCloudSchedule();base=100_000_000_000
    seed(s,base);s.take(base)
    seed(s,base+100_000_000);s.take(base+100_000_000)
    seed(s,base+500_000_000)
    assert s.take(base+510_000_000)[0]==base+500_000_000
    assert s.timeouts==2 and len(s.flights)==1
    assert s.take(base+520_000_000) is None
