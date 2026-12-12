"""Explicit process-role DDS profiles; no implicit transport switch."""
from pathlib import Path


def expected_profile(argv,primary,fallback=None):
    if fallback and not primary:raise ValueError('D diverse fallback requires explicit primary DDS profile')
    return fallback if fallback and any(Path(arg).name=='rear_original_fallback_node'for arg in argv)else primary
