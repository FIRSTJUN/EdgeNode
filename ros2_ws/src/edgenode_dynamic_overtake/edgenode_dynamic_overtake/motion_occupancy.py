"""Exact source ownership for future occupancy, never measured-body masking.

Only fresh, positively observed moving vehicle pieces can use timed prediction.
All unmatched, stationary, unknown and stale pieces remain fixed hazards. The
caller still checks EVERY current raw piece against the measured Ego body.
"""
from shapely.geometry import Polygon
from .traffic import projected_piece
from .traffic import convex_hull


def future_fixed_pieces(pieces, value, *, now_ns):
    source = value.get('source_stamp_ns')
    if not value.get('ready') or type(source) is not int or not -.05 <= (now_ns-source)/1e9 <= .6:
        return tuple(pieces)
    def key(piece):
        # Perception packets contain collinear support vertices; the planner
        # canonicalizes their exact convex solid before checking collision.
        # Equal hull vertices preserve exact source geometry, with no spatial
        # tolerance or approximate association to nearby objects.
        return tuple(sorted(convex_hull(piece)))
    owners = {}
    for track in value.get('tracks', []):
        if (not track.get('usable') or track.get('missed') or
                track.get('observed_ns') != source or track.get('motion') != 'MOVING' or
                not track.get('road_motion_conditioned') or track.get('lane') is None or
                track.get('heading_rad') is None):
            continue
        envelope = Polygon(projected_piece(track, 0., 0., 1.5))
        for piece in track.get('source_footprints_raw', []):
            # Exact ownership alone is insufficient if the predicted vehicle
            # envelope fails to contain its own current sensor observation.
            if envelope.covers(Polygon(piece)):
                owners.setdefault(key(piece), set()).add(track['id'])
    return tuple(piece for piece in pieces if len(owners.get(key(piece), ())) != 1)
