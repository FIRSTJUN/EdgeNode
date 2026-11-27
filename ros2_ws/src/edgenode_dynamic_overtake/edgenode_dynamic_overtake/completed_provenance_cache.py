"""Freeze completed A/B/C provenance once inside each D process.

The completed component packages deliberately remain unchanged.  Their
provenance helpers predate the D runtime and hash every Python source on every
call.  D publishes those identities on hot paths, so replace only the imported
consumer globals in this process with immutable, startup-validated snapshots.
"""
import hashlib
import json
import threading


class FrozenProvenance:
    """An immutable manifest/identity pair with copy-on-read manifest output."""

    __slots__ = ('_items', 'sha256')

    def __init__(self, items, sha256):
        object.__setattr__(self, '_items', tuple(items))
        object.__setattr__(self, 'sha256', sha256)

    def __setattr__(self, name, value):
        raise AttributeError('completed provenance is frozen')

    def manifest(self):
        return dict(self._items)

    def implementation_sha256(self):
        return self.sha256


def freeze_provenance(provenance, label):
    """Read once and reject a source tree that changed during the snapshot."""
    source_manifest = provenance.manifest()
    if (not isinstance(source_manifest, dict)
            or not all(isinstance(path, str) and isinstance(digest, str)
                       and len(digest) == 64
                       for path, digest in source_manifest.items())):
        raise RuntimeError(label + ' provenance manifest is malformed')
    items = tuple(sorted(source_manifest.items()))
    digest = hashlib.sha256(json.dumps(
        dict(items), sort_keys=True).encode()).hexdigest()
    # The completed component owns the identity formula.  Validate rather than
    # silently substituting D's copy of it; a concurrent source edit fails shut.
    if provenance.implementation_sha256() != digest:
        raise RuntimeError(label + ' provenance changed during D startup')
    return FrozenProvenance(items, digest)


_lock = threading.Lock()
_planning_cache = None
_tracking_cache = None


def install_completed_planning_provenance_cache():
    """Install frozen A/B identities in D's inherited planning consumers."""
    global _planning_cache
    import edgenode_normal_experiment.provenance as a_provenance
    import edgenode_normal_experiment.normal_safety as a_safety
    import edgenode_static20_experiment.provenance as b_provenance
    import edgenode_static20_experiment.static20_planner as b_planner
    import edgenode_static20_experiment.static20_node as b_node

    with _lock:
        if _planning_cache is None:
            _planning_cache = (
                freeze_provenance(a_provenance, 'phase A'),
                freeze_provenance(b_provenance, 'phase B'),
            )
        phase_a, phase_b = _planning_cache
        # These names were imported by value in the completed modules.  Patch
        # only this D process's module objects; no A/B source or default changes.
        a_safety.implementation_sha256 = phase_a.implementation_sha256
        b_planner.implementation_sha256 = phase_b.implementation_sha256
        b_node.a_sha = phase_a.implementation_sha256
        b_node.implementation_sha256 = phase_b.implementation_sha256
        b_node.manifest = phase_b.manifest
        return phase_a, phase_b


def install_completed_tracking_provenance_cache():
    """Install a frozen C identity in D's inherited tracking publisher."""
    global _tracking_cache
    import edgenode_dynamic_tracking.provenance as c_provenance
    import edgenode_dynamic_tracking.node as c_node

    with _lock:
        if _tracking_cache is None:
            _tracking_cache = freeze_provenance(c_provenance, 'phase C')
        c_node.implementation_sha256 = _tracking_cache.implementation_sha256
        c_node.manifest = _tracking_cache.manifest
        return _tracking_cache
