# Modular behavior selection

This package does not plan motion and does not supervise safety. It selects
exactly one module candidate for the unchanged Phase A Control node.

Phase A source and parameters remain untouched. The modular launch remaps only
its four Control-facing outputs into `/behavior/normal/*`. When no valid active
static candidate exists, those messages are forwarded without changing path or
speed values. A new module publishes one atomic `BehaviorPlan`; only a fresh,
explicitly active and valid plan can take selection. Missing, inactive, invalid
or stale B input returns selection to live A messages and never invents a stop,
hold, wait, recovery speed or replacement path.

The manager never republishes cached A messages periodically. This preserves
the existing Control timeout behavior if Phase A actually stops publishing.
Only the unchanged `edgenode_control` node publishes `/ctrl_cmd`.
