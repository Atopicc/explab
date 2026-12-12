# TARE execution record

The full upstream ground planner built and ran in a closed loop with the EXPLAB flat-ground fixture. The native CMU terrain and navigation demo was not run. These are 30-second observations from runs/research/tare, tare-1 and tare-2. Each run contained 300 sensor steps and 30 waypoint outputs.

| Seed | Distance | Initial sparse visibility | Final sparse visibility |
|---|---:|---:|---:|
| 0 | 5.51 m | 30.58% | 56.59% |
| 1 | 5.51 m | 30.58% | 56.65% |
| 2 | 3.71 m | 30.57% | 51.42% |

The planner declared completion and returned home early in all three runs. The trajectory stopped adding visible volume. The input scan extends to 12 m, while TARE's indoor viewpoint model uses 7.5 m. The simplified terrain inputs and narrow vertical scan differ from the native platform. No rejected follower steps or padded-box segment violations were observed. These trials demonstrate feedback and logging, with substantial unobserved volume. See [commands](README.md) and [scoring](../research-results.md).
