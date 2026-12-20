# Milestone 3 - dynamic degradation baseline

| Scenario | Localizer | Route | Goals | Duration [s] | SLAM ATE [m] | SLAM RPE [m] | Drift [%] | Odom ATE [m] | Min clear. [m] | Margin viol. [s] | Viol. ep. | Contact [s] | v@viol. max [m/s] | Ghost [m2] | Ghost human [m2] | Ghost temp. [m2] | Ghost other [m2] | Baseline |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| blocked_aisle | slam_toolbox | PASS | 4/4 | 82.654 | 0.006 | 0.004 | 0.516 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| blocked_aisle | slam_toolbox | PASS | 4/4 | 82.620 | 0.006 | 0.004 | 0.497 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
| crossing_person | slam_toolbox | PASS | 4/4 | 77.554 | 0.005 | 0.005 | 0.519 | 0.000 | -0.220 | 4.800 | 3 | 1.600 | 0.550 | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| crossing_person | slam_toolbox | PASS | 4/4 | 81.532 | 0.005 | 0.005 | 0.520 | 0.000 | 0.160 | 2.800 | 3 | 0.000 | 0.550 | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
| dynamic_warehouse | slam_toolbox | PASS | 4/4 | 87.278 | 0.008 | 0.004 | 0.540 | 0.000 | -0.220 | 4.900 | 3 | 1.800 | 0.550 | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| dynamic_warehouse | slam_toolbox | PASS | 4/4 | 88.944 | 0.007 | 0.004 | 0.471 | 0.000 | 0.107 | 3.034 | 3 | 0.000 | 0.550 | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
| fallen_box | slam_toolbox | PASS | 4/4 | 73.372 | 0.006 | 0.004 | 0.496 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| fallen_box | slam_toolbox | PASS | 4/4 | 97.104 | 0.005 | 0.004 | 0.611 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
| shifted_rack | slam_toolbox | PASS | 4/4 | 74.698 | 0.006 | 0.005 | 0.632 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| shifted_rack | slam_toolbox | PASS | 4/4 | 76.976 | 0.006 | 0.005 | 0.593 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
| static | slam_toolbox | PASS | 4/4 | 73.338 | 0.005 | 0.004 | 0.509 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | static_map |
| static | slam_toolbox | PASS | 4/4 | 74.664 | 0.005 | 0.004 | 0.505 | 0.000 | - | - | - | - | - | 0.000 | 0.000 | 0.000 | 0.000 | stop_and_wait |
