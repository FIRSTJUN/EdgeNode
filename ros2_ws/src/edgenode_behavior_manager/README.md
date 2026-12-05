# Modular behavior selection

This package does not plan motion and does not supervise safety. It selects
exactly one module candidate for the unchanged Phase A Control node.

Phase A source and parameters remain untouched. The modular launch remaps only
its four Control-facing outputs into `/behavior/normal/*`. When no valid active
static candidate exists, those messages are forwarded immediately without
changing path or speed values. Cross-topic arrival is deliberately not treated
as a planning-cycle identity: the existing scalar messages carry no generation
identifier. A new module publishes one atomic `BehaviorPlan` into the selector;
only a fresh, explicitly active, valid and positive-speed plan can take
selection. The legacy Control-facing topics remain asynchronous, so atomic
application inside Control requires a separate, explicitly approved interface
change. Missing, inactive, invalid or stale B input returns selection to live A
messages and never invents a stop, hold, wait, recovery speed or replacement
path.

The manager never republishes cached A messages periodically. This preserves
the existing Control timeout behavior if Phase A actually stops publishing.
Only the unchanged `edgenode_control` node publishes `/ctrl_cmd`.
