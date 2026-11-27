"""현재 원본 차선 구간 안에 D 진입·복귀를 제한한다."""
import math
from edgenode_planning.lane_geometry import LanePair,arc


def first_native_section(pair,network):
    if len(pair.ids)<=1:return pair
    try:
        original_id,adjacent_id=pair.ids[0]
        original=tuple(tuple(p)for p in network.links[original_id]['points'])
        adjacent=tuple(tuple(p)for p in network.links[adjacent_id]['points'])
        limit=arc(original)[-1]
        if (len(original)<2 or len(adjacent)<2
                or tuple(tuple(p)for p in pair.original[:len(original)])!=original
                or tuple(tuple(p)for p in pair.adjacent[:len(adjacent)])!=adjacent
                or not math.isclose(limit,pair.section_ends[0],rel_tol=0.,abs_tol=1e-7)):
            raise ValueError('native prefix mismatch')
        result=LanePair(original,adjacent,(pair.ids[0],),pair.side,(limit,))
        if hasattr(pair,'bank_crossings'):result.bank_crossings=pair.bank_crossings[:1]
        for name in ('bank_continuation','bank_lane_id'):
            if hasattr(pair,name):setattr(result,name,getattr(pair,name))
        return result
    except (KeyError,TypeError,IndexError,ValueError)as error:
        raise ValueError('D_FIRST_NATIVE_SECTION_UNPROVEN')from error
