# G1: the logs against robots drawn from the bands

G1 (P6b PR 4): each log's duty and VREF replayed through an ensemble drawn by the training sampler; pass = the log inside the ensemble's p5..p95. Logs validate, never fitted.

`python parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/tools/duty_replay.py --g1 parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-20_p6b_bands/results/g1/g1_inputs.json --bands final=parkour/parkour_tasks/parkour_tasks/crab_hex_forward_task/mdp/duty_actuator.py --bands before_widening=/tmp/claude-1000/s/628106202735/scratchpad/p6b4/main351/duty_actuator.py --bands provisional=/tmp/claude-1000/s/628106202735/scratchpad/p6b4/prov/duty_actuator.py --out parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-20_p6b_bands/results/g1`

256 robots, seed 4242. Inputs: `parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-20_p6b_bands/results/g1/g1_inputs.json` (sha256 f9dc62fd606c; each entry's `source` and `note` say where its log comes from, and 9 logs left out say why). Bands:
- final: `parkour/parkour_tasks/parkour_tasks/crab_hex_forward_task/mdp/duty_actuator.py` (sha256 13611c6d13ef)
- before_widening: `duty_actuator.py` (sha256 912341c6ca3b)
- provisional: `duty_actuator.py` (sha256 e41a016f8b5f)

No log here loads a joint: the stall force, k_f, the hold and the creep are not exercised (the SLA08's stall force stays provisional, 700-3000 N). The yaw's count ran against its duty sign on 12-17; G1 compares magnitudes (the sign is P3d's). Percentiles count ties as half; a robot that never moves has an infinite breakaway.

| log | item | statistic | log value | final: p5 / p50 / p95 | final: pct | final | before_widening: p5 / p50 / p95 | before_widening: pct | before_widening | provisional: p5 / p50 / p95 | provisional: pct | provisional |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| yaw_m1_2026_12_17 | pulse 1 (-0.15, 0.50 s) | count change (magnitude) [counts] | 8 | 0 / 0 / 27.4948 | 88.3 | pass | 0 / 0 / 25.0966 | 90.6 | pass | 0 / 0 / 0 | 96.5 | **FAIL** |
| yaw_m1_2026_12_17 | pulse 1 (-0.15, 0.50 s) | mean current reading [mA] | 841.857 | 393.25 / 656 / 898 | 87.9 | pass | 396 / 657.5 / 898 | 87.9 | pass | 428 / 664 / 898 | 87.5 | pass |
| yaw_m1_2026_12_17 | pulse 1 (-0.15, 0.50 s) | breakaway (first count sample moved) [s] | 0.1384 | 0.1384 / inf / inf | 5.9 | pass | 0.1384 / inf / inf | 4.3 | pass | inf / inf / inf | 2 | **FAIL** |
| yaw_m1_2026_12_17 | pulse 2 (+0.15, 0.50 s) | count change (magnitude) [counts] | 10 | 0 / 0 / 27.4948 | 88.7 | pass | 0 / 0 / 25.0966 | 91 | pass | 0 / 0 / 0 | 96.5 | **FAIL** |
| yaw_m1_2026_12_17 | pulse 2 (+0.15, 0.50 s) | mean current reading [mA] | 749.5 | 393.25 / 656 / 898 | 70.3 | pass | 396.188 / 657.5 / 898 | 69.5 | pass | 428 / 664 / 898 | 68.8 | pass |
| yaw_m1_2026_12_17 | pulse 2 (+0.15, 0.50 s) | breakaway (first count sample moved) [s] | 0.1155 | 0.1155 / inf / inf | 2.7 | pass | 0.1656 / inf / inf | 2.1 | **FAIL** | inf / inf / inf | 0.8 | **FAIL** |
| p3a_s1_commission_sla08_y11b | pulse 1 (+0.30, 0.40 s) | count change (magnitude) [counts] | 23 | 11.344 / 29.9522 / 46.3865 | 30.9 | pass | 11.344 / 29.9522 / 46.3865 | 30.9 | pass | 19.3582 / 34.2016 / 48.875 | 12.1 | pass |
| p3a_s1_commission_sla08_y11b | pulse 1 (+0.30, 0.40 s) | mean current reading [mA] | 1418.5 | 906.042 / 2278.25 / 3858.87 | 16.4 | pass | 906.042 / 2278.25 / 3858.87 | 16.4 | pass | 868.25 / 2086.5 / 3697.83 | 21.9 | pass |
| p3a_s1_commission_sla08_y11b | pulse 1 (+0.30, 0.40 s) | breakaway (first count sample moved) [s] | 0.3 | 0.102 / 0.2 / 0.4 | 79.3 | pass | 0.102 / 0.2 / 0.4 | 79.3 | pass | 0.102 / 0.16 / 0.3 | 94.7 | pass |
| p3a_s1_commission_sla08_y11b | pulse 2 (-0.30, 0.40 s) | count change (magnitude) [counts] | 15 | 11.344 / 29.9522 / 46.3865 | 9.8 | pass | 11.344 / 29.9522 / 46.3865 | 9.8 | pass | 19.3582 / 34.2016 / 48.875 | 4.3 | **FAIL** |
| p3a_s1_commission_sla08_y11b | pulse 2 (-0.30, 0.40 s) | mean current reading [mA] | 1171.17 | 867.5 / 2167.5 / 3857.63 | 13.3 | pass | 867.5 / 2167.5 / 3857.63 | 13.3 | pass | 801.5 / 1974.33 / 3687.92 | 18 | pass |
| p3a_s1_commission_sla08_y11b | pulse 2 (-0.30, 0.40 s) | breakaway (first count sample moved) [s] | 0.24 | 0.08 / 0.24 / 0.38 | 59.4 | pass | 0.08 / 0.24 / 0.38 | 59.4 | pass | 0.08 / 0.18 / 0.28 | 80.7 | pass |
| p3a_s1_commission_yh8_y12b | pulse 1 (+0.30, 0.40 s) | count change (magnitude) [counts] | 54 | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass |
| p3a_s1_commission_yh8_y12b | pulse 1 (+0.30, 0.40 s) | mean current reading [mA] | 732.167 | 371.25 / 663.25 / 1121.62 | 60.2 | pass | 371.25 / 663.25 / 1121.62 | 60.2 | pass | 371.25 / 663.25 / 1121.62 | 60.2 | pass |
| p3a_s1_commission_yh8_y12b | pulse 1 (+0.30, 0.40 s) | breakaway (first count sample moved) [s] | 0.1 | 0.1 / 0.1 / 0.14 | 44.7 | pass | 0.1 / 0.1 / 0.14 | 44.7 | pass | 0.1 / 0.1 / 0.14 | 44.7 | pass |
| p3a_s1_commission_yh8_y12b | pulse 2 (-0.30, 0.40 s) | count change (magnitude) [counts] | 52 | 37.1998 / 49.8241 / 62.2697 | 60.5 | pass | 37.1998 / 49.8241 / 62.2697 | 60.5 | pass | 37.1998 / 49.8241 / 62.2697 | 60.5 | pass |
| p3a_s1_commission_yh8_y12b | pulse 2 (-0.30, 0.40 s) | mean current reading [mA] | 649.333 | 371.25 / 663.25 / 1121.62 | 47.7 | pass | 371.25 / 663.25 / 1121.62 | 47.7 | pass | 371.25 / 663.25 / 1121.62 | 47.7 | pass |
| p3a_s1_commission_yh8_y12b | pulse 2 (-0.30, 0.40 s) | breakaway (first count sample moved) [s] | 0.1 | 0.1 / 0.1 / 0.14 | 44.7 | pass | 0.1 / 0.1 / 0.14 | 44.7 | pass | 0.1 / 0.1 / 0.14 | 44.7 | pass |
| p3a_s1_commission_yh8_y12 | pulse 1 (-0.30, 0.40 s) | count change (magnitude) [counts] | 54 | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass | 37.1998 / 49.8241 / 62.2697 | 68.4 | pass |
| p3a_s1_commission_yh8_y12 | pulse 1 (-0.30, 0.40 s) | mean current reading [mA] | 694.667 | 368.25 / 640 / 1119.25 | 59 | pass | 368.25 / 640 / 1119.25 | 59 | pass | 368.25 / 640 / 1119.25 | 59 | pass |
| p3a_s1_commission_yh8_y12 | pulse 1 (-0.30, 0.40 s) | breakaway (first count sample moved) [s] | 0.08 | 0.08 / 0.08 / 0.14 | 28.3 | pass | 0.08 / 0.08 / 0.14 | 28.3 | pass | 0.08 / 0.08 / 0.14 | 28.3 | pass |
| p3a_s1_run8_yh8_y14 | - leg (-0.30, -675 -> -2150) | mid-stroke speed (10-90 % of travel) [counts/s] | 148.6 | 101.377 / 130.966 / 156.54 | 84.4 | pass | 101.377 / 130.966 / 156.54 | 84.4 | pass | 101.377 / 130.966 / 156.54 | 84.4 | pass |
| p3a_s1_run8_yh8_y14 | + leg (+0.30, -2150 -> 0) | mid-stroke speed (10-90 % of travel) [counts/s] | 149.1 | 101.378 / 130.968 / 156.549 | 85.2 | pass | 101.378 / 130.968 / 156.549 | 85.2 | pass | 101.378 / 130.968 / 156.549 | 85.2 | pass |
| p3a_s1_run9_yh8_y15 | - leg (-0.30, 0 -> -2148) | mid-stroke speed (10-90 % of travel) [counts/s] | 148.6 | 101.375 / 130.971 / 156.542 | 84 | pass | 101.375 / 130.971 / 156.542 | 84 | pass | 101.375 / 130.971 / 156.542 | 84 | pass |
| p3a_s1_run9_yh8_y15 | + leg (+0.30, -2148 -> -1068) | mid-stroke speed (10-90 % of travel) [counts/s] | 151.6 | 101.376 / 130.959 / 156.557 | 88.3 | pass | 101.376 / 130.959 / 156.557 | 88.3 | pass | 101.376 / 130.959 / 156.557 | 88.3 | pass |
| p3a_s1_run10_yh8_y16 | - leg (-0.30, -1062 -> -2150) | mid-stroke speed (10-90 % of travel) [counts/s] | 150.1 | 101.377 / 130.976 / 156.554 | 86.3 | pass | 101.377 / 130.976 / 156.554 | 86.3 | pass | 101.377 / 130.976 / 156.554 | 86.3 | pass |
| p3a_s1_run13_yh8_y23a | + leg (+0.50, -2150 -> 3) | mid-stroke speed (10-90 % of travel) [counts/s] | 261 | 204.932 / 235.816 / 270.701 | 89.1 | pass | 204.932 / 235.816 / 270.701 | 89.1 | pass | 204.932 / 235.816 / 270.701 | 89.1 | pass |
| p3a_s1_run14_yh8_seek_200mv | - leg (-0.50, 3 -> -2151) | mid-stroke speed (10-90 % of travel) [counts/s] | 219.8 | 204.948 / 235.813 / 270.667 | 21.1 | pass | 204.948 / 235.813 / 270.667 | 21.1 | pass | 204.948 / 235.813 / 270.667 | 21.1 | pass |
| p3a_s1_run14_yh8_seek_200mv | + leg (+0.50, -2151 -> -1) | mid-stroke speed (10-90 % of travel) [counts/s] | 188.2 | 204.933 / 235.827 / 270.674 | 0 | outside: known exception | 204.933 / 235.827 / 270.674 | 0 | outside: known exception | 204.933 / 235.827 / 270.674 | 0 | outside: known exception |
| p3a_s1_run14_yh8_seek_300mv | - leg (-0.50, -1 -> -2152) | mid-stroke speed (10-90 % of travel) [counts/s] | 262.3 | 204.936 / 235.839 / 270.672 | 90.2 | pass | 204.936 / 235.839 / 270.672 | 90.2 | pass | 204.936 / 235.839 / 270.672 | 90.2 | pass |
| p3a_s1_run14_yh8_seek_300mv | + leg (+0.50, -2152 -> 3) | mid-stroke speed (10-90 % of travel) [counts/s] | 261.2 | 204.927 / 235.81 / 270.665 | 89.5 | pass | 204.927 / 235.81 / 270.665 | 89.5 | pass | 204.927 / 235.81 / 270.665 | 89.5 | pass |
| p3a_s1_run7_yh8_y13 | - leg (-0.30, -52 -> -675) | mid-stroke speed (10-90 % of travel) [counts/s] | 132.1 | 101.372 / 130.922 / 156.57 | 52 | pass | 101.372 / 130.922 / 156.57 | 52 | pass | 101.372 / 130.922 / 156.57 | 52 | pass |
| p3a_s1_run7_yh8_y13 | - leg (-0.30, -52 -> -675) | running current reading (10-90 % of travel) [mA] | 613 | 364.194 / 640 / 1119.25 | 43 | pass | 364.194 / 640 / 1119.25 | 43 | pass | 364.194 / 640 / 1119.25 | 43 | pass |
| p3a_s1_run11_sla08_y17 | - leg (-0.50, 156 -> 2) | mid-stroke speed (10-90 % of travel) [counts/s] | 176 | 148.123 / 184.159 / 244.444 | 38.7 | pass | 148.123 / 184.159 / 244.444 | 38.7 | pass | 148.123 / 184.159 / 244.081 | 38.7 | pass |
| p3a_s1_run11_sla08_y17 | - leg (-0.50, 156 -> 2) | running current reading (10-90 % of travel) [mA] | 1169 | 772.25 / 1874 / 3644.75 | 20.3 | pass | 772.25 / 1874 / 3644.75 | 20.3 | pass | 772.25 / 1874 / 3644.75 | 20.3 | pass |
| p3a_s1_run11_sla08_y17 | + leg (+0.50, 1 -> 594) | mid-stroke speed (10-90 % of travel) [counts/s] | 163.6 | 148.067 / 184.166 / 244.284 | 19.5 | pass | 148.067 / 184.166 / 244.284 | 19.5 | pass | 148.067 / 184.129 / 244.19 | 19.5 | pass |
| p3a_s1_run11_sla08_y17 | + leg (+0.50, 1 -> 594) | running current reading (10-90 % of travel) [mA] | 1163.33 | 772.25 / 1874 / 3644.75 | 19.9 | pass | 772.25 / 1874 / 3644.75 | 19.9 | pass | 772.25 / 1874 / 3644.75 | 19.9 | pass |
| p3a_s1_run12_sla08_y18 | - leg (-0.50, 594 -> 0) | mid-stroke speed (10-90 % of travel) [counts/s] | 169.7 | 148.051 / 184.119 / 244.225 | 27.7 | pass | 148.051 / 184.119 / 244.225 | 27.7 | pass | 148.086 / 184.119 / 244.319 | 27.7 | pass |
| p3a_s1_run12_sla08_y18 | - leg (-0.50, 594 -> 0) | running current reading (10-90 % of travel) [mA] | 1248.89 | 772.25 / 1874 / 3644.75 | 24.2 | pass | 772.25 / 1874 / 3644.75 | 24.2 | pass | 772.25 / 1874 / 3644.75 | 24.2 | pass |
| p3a_s1_run1_sla08_y18b | - leg (-0.50, 36 -> 2) | mid-stroke speed (10-90 % of travel) [counts/s] | 194.3 | 147.027 / 182.55 / 239.124 | 60.2 | pass | 147.027 / 182.55 / 239.124 | 60.2 | pass | 147.027 / 182.55 / 239.124 | 60.5 | pass |
| p3a_s1_run1_sla08_y18b | + leg (+0.50, 2 -> 298) | mid-stroke speed (10-90 % of travel) [counts/s] | 169.1 | 148.048 / 184.212 / 244.187 | 27 | pass | 148.048 / 184.212 / 244.187 | 27 | pass | 148.048 / 184.212 / 244.187 | 27 | pass |
| p3a_s1_run2_sla08_y18c | - leg (-0.50, 304 -> 2) | mid-stroke speed (10-90 % of travel) [counts/s] | 172.6 | 148.018 / 184.15 / 244.287 | 35.5 | pass | 148.018 / 184.15 / 244.287 | 35.5 | pass | 148.064 / 184.15 / 244.287 | 35.5 | pass |
| p3a_s1_run2_sla08_y18c | + leg (+0.50, 2 -> 298) | mid-stroke speed (10-90 % of travel) [counts/s] | 162.2 | 148.048 / 184.212 / 244.187 | 18.8 | pass | 148.048 / 184.212 / 244.187 | 18.8 | pass | 148.048 / 184.212 / 244.187 | 18.8 | pass |
| p3a_s1_run3_sla08_ps1 | - leg (-0.50, 301 -> 0) | mid-stroke speed (10-90 % of travel) [counts/s] | 172 | 148.05 / 184.173 / 244.281 | 33.2 | pass | 148.05 / 184.173 / 244.281 | 33.2 | pass | 148.05 / 184.173 / 244.219 | 33.2 | pass |
| p3a_s1_run3_sla08_ps1 | - leg (-0.50, 301 -> 0) | running current reading (10-90 % of travel) [mA] | 1123.14 | 772.25 / 1874 / 3644.75 | 18.4 | pass | 772.25 / 1874 / 3644.75 | 18.4 | pass | 772.25 / 1874 / 3644.75 | 18.4 | pass |
| p3a_s1_stick_ps2_sla08 | + leg (+0.27, 0 -> 593) | mid-stroke speed (10-90 % of travel) [counts/s] | 86.9 | 56.1229 / 83.5212 / 119.196 | 57 | pass | 56.1229 / 83.5212 / 119.196 | 57 | pass | 56.1229 / 83.5212 / 119.204 | 57 | pass |
| p3a_s1_stick_ps2_sla08 | + leg (+0.27, 0 -> 593) | running current reading (10-90 % of travel) [mA] | 903.292 | 772.25 / 1874 / 3634.5 | 9.4 | pass | 772.25 / 1874 / 3634.5 | 9.4 | pass | 772.25 / 1874 / 3634.5 | 9.4 | pass |
| p3a_s1_stick_ps4_sla08 | - leg (-0.27, 376 -> 309) | mid-stroke speed (10-90 % of travel) [counts/s] | 86.6 | 56.2013 / 82.908 / 119.111 | 58.2 | pass | 56.2013 / 82.908 / 119.111 | 58.2 | pass | 56.1979 / 83.2052 / 119.177 | 57.4 | pass |
| p3a_s1_stick_ps4_sla08 | - leg (-0.27, 376 -> 309) | running current reading (10-90 % of travel) [mA] | 938.818 | 772.25 / 1843.95 / 3621 | 11.3 | pass | 772.25 / 1843.95 / 3621 | 11.3 | pass | 772.25 / 1867.98 / 3621 | 10.9 | pass |
| p3a_s1_stick_ps4_sla08 | - leg (-0.27, 376 -> 309) | breakaway (first count sample moved) [s] | 0.1326 | 0.1201 / 0.2326 / 0.3826 | 16.4 | pass | 0.1201 / 0.2326 / 0.3826 | 16.4 | pass | 0.0827 / 0.1826 / 0.2829 | 22.5 | pass |
| p1_g4_sla08_2026_12_14 | + leg (stick, 148 -> 453) | mid-stroke speed (10-90 % of travel) [counts/s] | 95.7 | 74.8743 / 97.3666 / 134.621 | 46.9 | pass | 74.8743 / 97.3666 / 134.621 | 46.9 | pass | 74.8907 / 97.3472 / 134.64 | 46.9 | pass |
| p1_g4_sla08_2026_12_14 | + leg (stick, 148 -> 453) | running current reading (10-90 % of travel) [mA] | 995.686 | 772.25 / 1874 / 3644.75 | 11.7 | pass | 772.25 / 1874 / 3644.75 | 11.7 | pass | 772.25 / 1874 / 3644.75 | 11.7 | pass |
| p1_g4_sla08_2026_12_14 | - leg (stick, 453 -> 147) | mid-stroke speed (10-90 % of travel) [counts/s] | 97.9 | 74.335 / 96.0384 / 132.576 | 53.5 | pass | 74.335 / 96.0384 / 132.576 | 53.5 | pass | 73.5938 / 96.0005 / 132.468 | 53.5 | pass |
| p1_g4_sla08_2026_12_14 | - leg (stick, 453 -> 147) | running current reading (10-90 % of travel) [mA] | 990.56 | 772.25 / 1874 / 3644.75 | 11.7 | pass | 772.25 / 1874 / 3644.75 | 11.7 | pass | 772.25 / 1874 / 3644.75 | 12.1 | pass |
| p1_g4_yh8_2026_12_14 | + leg (stick, 2 -> 298) | mid-stroke speed (10-90 % of travel) [counts/s] | 139.3 | 97.0911 / 127.209 / 152.112 | 75.4 | pass | 97.0911 / 127.209 / 152.112 | 75.4 | pass | 97.0911 / 127.209 / 152.112 | 75.4 | pass |
| p1_g4_yh8_2026_12_14 | + leg (stick, 2 -> 298) | running current reading (10-90 % of travel) [mA] | 625.177 | 368.25 / 640 / 1119.25 | 45.7 | pass | 368.25 / 640 / 1119.25 | 45.7 | pass | 368.25 / 640 / 1119.25 | 45.7 | pass |
| p1_g4_yh8_2026_12_14 | - leg (stick, 298 -> 198) | mid-stroke speed (10-90 % of travel) [counts/s] | 133.4 | 95.8121 / 122.888 / 146.52 | 70.7 | pass | 95.8121 / 122.888 / 146.52 | 70.7 | pass | 95.8121 / 122.888 / 146.52 | 70.7 | pass |
| p1_g4_yh8_2026_12_14 | - leg (stick, 298 -> 198) | running current reading (10-90 % of travel) [mA] | 622.917 | 368.25 / 640 / 1119.25 | 45.3 | pass | 368.25 / 640 / 1119.25 | 45.3 | pass | 368.25 / 640 / 1119.25 | 45.3 | pass |
| p1_g4_yh8_2026_12_14 | + leg (stick, 198 -> 298) | mid-stroke speed (10-90 % of travel) [counts/s] | 123.1 | 92.7279 / 118.519 / 140.659 | 57.4 | pass | 92.7279 / 118.519 / 140.659 | 57.4 | pass | 92.7279 / 118.519 / 140.659 | 57.4 | pass |
| p1_g4_yh8_2026_12_14 | + leg (stick, 198 -> 298) | running current reading (10-90 % of travel) [mA] | 683.308 | 368.25 / 640 / 1119.25 | 57 | pass | 368.25 / 640 / 1119.25 | 57 | pass | 368.25 / 640 / 1119.25 | 57 | pass |

final: 59 of 60 inside p5..p95, 1 known exception.

before_widening: 58 of 60 inside p5..p95, 1 known exception, 1 outside.

provisional: 54 of 60 inside p5..p95, 1 known exception, 5 outside.

Known exceptions (outside, reported, never counted as a pass):
- p3a_s1_run14_yh8_seek_200mv, + leg (+0.50, -2151 -> -1), mid-stroke speed (10-90 % of travel): Nick 12-21: the stroke ran at its current limit (659 mA peak against 0.66 A nominal at 200 mV; P3a-RESULTS: 'At 200 mV the current limit slowed it'; 261-262 counts/s at 300 and 1000 mV). The law has no current-limited speed, and training draws knee VREFs from 1000 to 3000 mV; the YH8's speed band was not widened for it
