# ARiADNE execution record

The authors' updated 2D simulator ran with the checkpoint from their separate ROS repository. The policy loaded strictly, with no retraining. Two passes with seed 0 produced the same step counts, travel distances and final fractions. Evidence is under runs/research/ariadne-{1,2,3} and runs/research-check/ariadne-{1,2,3}.

| Map | Decisions | Distance | Initial free-cell fraction | Final |
|---|---:|---:|---:|---:|
| 1.png | 45 | 236.77 m | 14.02% | 100% |
| 2.png | 73 | 415.23 m | 8.12% | 99.9955% |
| 3.png | 43 | 235.45 m | 14.40% | 100% |

All three stopped at zero graph utility. Map 2 shows why this condition does not imply perfect coverage. The denominator is the number of free cells in the simulator's ground truth. No common 3D evaluation or paper test-set replication was performed. See [commands and model provenance](README.md).
