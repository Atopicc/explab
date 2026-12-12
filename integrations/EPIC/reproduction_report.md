# EPIC experiment record

All 19 selected packages built. The original garage simulation ran with MARSIM and a graphical OpenGL context. The final log contains 31 new trajectory publication messages and 171 optimization failure messages during repeated planning. Retain both when interpreting this demo.

The recorded path length was 14.48 m over 27.48 s including startup. The sample contains 644 odometry messages, 26 nonempty point clouds and 438 position commands. Evidence is under runs/framework/EPIC/verified, including native.bag, native.json, launch.log, report/trajectory.csv and report/summary.json. An earlier run had shutdown exceptions from the sensor timers and subscriber lifetimes. The repeated run after the compatibility changes had no such exceptions.

Native build and demo were exercised. No shared-scene coverage or contact ground truth is available for the garage. No published metrics were reproduced. See the FUEL report for the shared-scene experiment.
