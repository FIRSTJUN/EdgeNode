# Bounded overload diagnostics

The node is disabled by default. When enabled it holds ten seconds of compact
metrics in memory and writes one JSON event record after at most five seconds
of post-event evidence. It does not decode or store camera images, subscribe to
PointCloud2, run inference, publish control, or write continuously.

Records are written below `/workspace/local_data/diagnostics/` and ignored by
Git. `confirmed_root_cause` stays `UNKNOWN` unless a direct event supplies
causal evidence; producer gaps, DDS receipt gaps and processing durations are
reported separately.

```bash
ls -1t /workspace/local_data/diagnostics/*.json | head
jq '{first_anomaly, timeline_events, confirmed_root_cause}' \
  "$(ls -1t /workspace/local_data/diagnostics/*.json | head -1)"
```
