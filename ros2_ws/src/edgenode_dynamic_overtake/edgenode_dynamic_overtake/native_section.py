"""현재 native 구간과 증명된 F paired-successor 경계를 제한한다."""
import math
from edgenode_planning.lane_geometry import LanePair,arc
from edgenode_planning.lattice_path import center_suffix
from .native_handoff import MAXIMUM_NATIVE_HANDOFF_EXTENSION_M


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


def _concatenate_exact(network, identifiers):
    points=[];previous=None
    for identifier in identifiers:
        link=network.links[identifier];source=link['points']
        if len(source)<2:raise ValueError('short native link')
        if previous is not None and (
                previous.get('to_node_idx')!=link.get('from_node_idx') or
                math.dist(points[-1][:2],source[0][:2])>1e-7):
            raise ValueError('discontinuous native links')
        for point in source:
            if not points or math.dist(points[-1][:2],point[:2])>1e-9:
                points.append(tuple(point))
        previous=link
    return tuple(points)


def with_paired_native_handoff(pair,network,extension_m):
    """Use only an exact reciprocal paired successor prefix for F return.

    This extends neither traffic permission nor the active route by
    inference.  Both original and adjacent successor links must already be
    the next exact sections of the precomputed LanePair.  The endpoint is an
    existing native map vertex so the separate Global Path handoff proof can
    continue from the identical point.
    """
    if (not math.isfinite(extension_m) or
            not 0.<extension_m<=MAXIMUM_NATIVE_HANDOFF_EXTENSION_M):
        raise ValueError('D_PAIRED_NATIVE_HANDOFF_EXTENSION_INVALID')
    if len(pair.ids)<2 or len(pair.section_ends)<2:
        raise ValueError('D_PAIRED_NATIVE_HANDOFF_SUCCESSOR_UNPROVEN')
    # Retain the original exact first-section proof as a prerequisite.
    first_native_section(pair,network)
    original_ids=tuple(row[0] for row in pair.ids[:2])
    adjacent_ids=tuple(row[1] for row in pair.ids[:2])
    opposite='right' if pair.side=='left' else 'left'
    try:
        if (network.neighbor(original_ids[1],pair.side)!=adjacent_ids[1] or
                network.neighbor(adjacent_ids[1],opposite)!=original_ids[1]):
            raise ValueError('nonreciprocal successor')
        expected_original=_concatenate_exact(network,original_ids)
        expected_adjacent=_concatenate_exact(network,adjacent_ids)
        first_end=arc(network.links[original_ids[0]]['points'])[-1]
        second_end=arc(expected_original)[-1]
        if (tuple(tuple(point) for point in
                  pair.original[:len(expected_original)])!=expected_original or
                tuple(tuple(point) for point in
                  pair.adjacent[:len(expected_adjacent)])!=expected_adjacent or
                not math.isclose(pair.section_ends[0],first_end,
                    rel_tol=0.,abs_tol=1e-7) or
                not math.isclose(pair.section_ends[1],second_end,
                    rel_tol=0.,abs_tol=1e-7)):
            raise ValueError('paired successor prefix mismatch')
        maximum=min(second_end,first_end+extension_m)
        vertices=[(station,index) for index,station in
            enumerate(pair.original_arc) if first_end+1e-7<station<=maximum+1e-7]
        if not vertices:raise ValueError('no bounded successor vertex')
        finish,index=max(vertices)
        crossing=pair.at(finish)
        if crossing is None:raise ValueError('paired successor cross section')
        original=tuple(tuple(point) for point in pair.original[:index+1])
        adjacent=tuple(center_suffix(pair.adjacent,0.,crossing['adjacent_s']))
        result=LanePair(original,adjacent,tuple(pair.ids[:2]),pair.side,
            (first_end,finish))
        if hasattr(pair,'bank_crossings'):
            result.bank_crossings=tuple(pair.bank_crossings[:2])
        for name in ('bank_continuation','bank_lane_id'):
            if hasattr(pair,name):setattr(result,name,getattr(pair,name))
        result.native_paired_handoff_evidence=dict(
            basis='EXACT_RECIPROCAL_ORDINARY_PAIRED_SUCCESSOR_PREFIX',
            original_link_ids=original_ids,adjacent_link_ids=adjacent_ids,
            first_section_end_s=first_end,paired_limit_s=finish,
            extension_m=finish-first_end,
            maximum_extension_m=MAXIMUM_NATIVE_HANDOFF_EXTENSION_M,
            existing_native_vertex_endpoint=True,
            no_permission_beyond_bounded_pair=True)
        return result
    except (AttributeError,KeyError,TypeError,IndexError,ValueError)as error:
        raise ValueError('D_PAIRED_NATIVE_HANDOFF_SUCCESSOR_UNPROVEN')from error
