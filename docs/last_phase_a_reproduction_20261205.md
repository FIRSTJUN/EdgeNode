# Last Phase A reproduction — 2026-12-05

## Baseline

- Branch: `Last`
- Phase A base: `fc81ffb`
- Isolated prefix: `/tmp/last_phase_a_isolated_20261205`
- Trial: `local_data/last_phase_a_baseline_20261205/full_normal_01`
- ROS bag: not recorded

The original Phase A launch completed the saved route in MORAI without an
obstacle or collision. It followed 2438.690 m, reached 59.814 km/h, remained in
the `NORMAL` phase, stopped at the goal and restored the vehicle. Maximum
reported control path error was 0.367 m.

The active-run speed distribution was 7.988 / 14.583 / 32.122 / 59.746 /
59.814 km/h for minimum / p05 / median / p95 / maximum. This preserves the
observed Phase A result rather than hiding that its existing sharp-curve logic
can fall below the requested 30 km/h. Per instruction, no Phase A algorithm,
parameter, Pure Pursuit, PID, path or safety source was changed.

## Selector comparison and boundary finding

The first no-B modular run stopped at 1212.609 m with
`NORMAL_FORBIDDEN_BOUNDARY:B219BS010394`. The direct and modular runs used the
same byte-identical Global Path (`sha256:13091868daf2b6da33c14f5e3beb5e3f28d090c40cdfcb0ddefa813f9bbad617`).

At the closest common probe near `(74.22, 1911.31)`, Control had the same
local-path point sequence, a positive target near 20 km/h and the `NORMAL`
steering configuration (4.0 m lookahead) in both runs. The direct run retained
approximately 76 mm of body clearance to `B219BS010394`. The modular trajectory
had approximately 0.5 mm static clearance and its previous-to-current swept
body touched the boundary about 2 m before the route's permitted merge window.
The existing Phase A boundary stop therefore reacted to a real early envelope
contact; it was not a false boundary identifier.

The legacy path, speed, target-error and avoidance-state scalar topics contain
no common generation identifier. Their cross-topic arrival cannot prove a
planning cycle, and target speed is not used as a completion marker. Normal A
messages remain immediate value-preserving pass-throughs.

Strict atomic A/B application inside Control requires an optional single
`BehaviorPlan` input that updates path, speed, error and control state in one
callback. This interface has been reported but is not implemented without user
approval. A second pending interface issue is preventing A's original-path
obstacle latch only while B is selected; reset/restart recovery is not an
acceptable substitute. No A or Control source has been changed.
