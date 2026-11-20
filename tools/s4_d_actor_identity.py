"""Resolve MORAI pooled actor identity for scene setup and audit only."""
import math


def resolve_spawned_actor(requested, inventory, known_ids, target):
    """Require one new actual actor at the requested stationary placement.

    MORAI may acknowledge a requested ID while reusing a pooled vehicle's old ID.
    The complete inventory, rather than the acknowledgement, owns cleanup/audit ID.
    No result from this helper is a Planning input.
    """
    added = [s for s in inventory.get('states', [])
             if s['actor_info']['id']['value'] not in known_ids]
    if len(added) != 1:
        raise RuntimeError('Spawn inventory must contain exactly one new actor')
    state = added[0]
    actual = state['actor_info']
    if actual.get('object_type') != 'OBJECT_TYPE_VEHICLE':
        raise RuntimeError('Spawn inventory new actor is not a vehicle')
    position = state['transform']['location']
    desired = target['location']
    if math.hypot(position['x'] - desired['x'], position['y'] - desired['y']) > .5:
        raise RuntimeError('Spawn inventory new actor is outside requested placement')
    if math.sqrt(sum(v * v for v in state.get('velocity', {}).values())) > .15:
        raise RuntimeError('Spawn inventory actor is moving before admission')
    return actual, dict(requested=requested, actual=actual,
                       pooled_identity_reused=requested != actual,
                       actual_state=state, verified=True)
