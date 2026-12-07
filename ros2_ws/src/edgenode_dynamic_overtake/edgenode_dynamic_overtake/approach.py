"""Pure measured-pose bridge extracted from the former static20 search."""

from edgenode_planning.lattice_path import transition


def matched_approach_prefix(guide, pose, curvature, station, advance):
    """C2 bridge from the measured pose to a future point on ``guide``."""
    return transition(
        pose[:2], pose[2], curvature, guide, station + advance, advance)
