# How to interpret the measurements

## Protocol

1. Fix the camera and MPU6050 together. Start with a static view and let the gyro settle.
2. Record twelve seconds: two seconds still, four of small horizontal motion, four of intentional panning and two still. Keep a textured edge visible beside a featureless region.
3. Use the same input frames for the baseline and assisted runs. Score their intersection and report coverage alongside the RMS. Poor tracking can remove exactly the intervals of most interest.
4. Inspect the takeover counter. A recording with no takeover is useful for pairing and preview profiling, but cannot validate the fallback.
5. Repeat with a different background. Record camera settings, frame drops, texture coverage and timing. Do not tune on the independent recording.

## Reference observations

| Check | Observation | Scope |
| --- | --- | --- |
| Horizontal residual | 8.101 → 5.390 px RMS | 229 of 346 windows scored in common on one replay |
| Holdout pairing | 714 frames matched across two clips | Neither triggered takeover |
| Preview throughput | 15.08 → 26.50 fps | Separate 12 s captures before and after UI work |
| Preview P95 | 149.98 → 100.98 ms | Dequeue to first paint, not sensor-to-display latency |

The preview work moved 3D rendering off the GTK main thread, reduced the preview decode size and discarded obsolete display work during backlog. Different live inputs limit causal attribution.

## Implementation

- [Time pairing](../src/dual_probe.py) uses a common host monotonic clock and a 40 ms matching limit. This is software alignment, not a shared hardware trigger.
- [Flow](../src/flow.hpp) checks forward and backward tracks. [Motion estimation](../src/fusion.py) and the [stabilizer](../src/stabilizer.py) combine available evidence.
- [Offline analysis](../src/eis_report.py), [drop experiments](../src/drop_test.py) and [preview metrics](../src/acceptance.py) operate at different stages of the pipeline.

The values above summarize past bench runs. Public CI uses synthetic inputs and build checks. Original home video and sensor recordings are not distributed.
