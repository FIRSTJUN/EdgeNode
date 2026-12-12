"""A proven negative time gate cannot wait for positive-validation CPU slack."""
from .reported_time import reported_time_view


def active_time_rejection(planner, value, matched_source_ns):
    if (getattr(planner, 'dynamic', None) is None
            or not getattr(planner, 'reported_time_enabled', False)
            or value.get('ready') is not True
            or type(matched_source_ns) is not int
            or value.get('source_stamp_ns') != matched_source_ns):
        return ''
    # Use the exact original conversion validator, including .15 precision,
    # source brackets, full covariance and original confidence validation.
    # This grants no motion, never changes an estimate, and retains no cache.
    if reported_time_view(value) is None:
        return 'D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER'
    return ''
