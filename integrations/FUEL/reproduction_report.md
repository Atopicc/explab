# FUEL experiment record

The final Catkin build completed 22 selected packages. The office demo emitted 569 sampled odometry messages, 56 sampled depth images and 479 sampled position commands. The sampled path length was 23.58 m over 27.27 s including startup. Evidence is in runs/framework/FUEL/verified.

In the EXPLAB two-room adaptation, FUEL reported FINISH. The sampled trajectory was 17.01 m over 27.24 s. The evaluator paired 56 images with interpolated odometry, rejected gaps above 100 ms, sampled every 16th row and column, and limited rays by ground-truth first intersections. Coverage increased from 4.36% to 100% of 2,864 reachable free voxels. This is a discrete offline measurement of a live simulated loop. It depends on the specific renderer, startup, sampling and spatial resolution.

The controller logged lower-bound warnings. A conservative 0.25 m expanded-box sweep flagged 23 recorded segments. These flags do not measure actual contacts. No collision-free claim is made. See runs/framework/FUEL/verified-common/score, native.bag and launch.log. Earlier attempts had a wrong sensor topic, a premature trigger and a ROS timer teardown error. The final runs used depth, delayed triggering and local timer lifetimes.

Build, native demo and common-scene adapter were exercised. Published speed and comparison results were not reproduced.
