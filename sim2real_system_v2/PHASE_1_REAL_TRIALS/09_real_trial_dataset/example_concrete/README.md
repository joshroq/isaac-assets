# Real-trial dataset: concrete (concrete_20261111_140923_from_v1)

Status **complete**: 72/72 trials recorded. Started 2026-11-12T08:16:05, updated 2026-11-30T21:46:01. Code 4afbdea (+uncommitted changes).

Tests: T1_straight, T2_spin, T3_speed_sweep, T3b_top_speed, T4_arc, T5_stop, T6_spin_sweep, R1_straight_fb, R2_spin_rates, R3_arcs_slow, R4_arcs_fast, R5_nav_pattern. Sets: fit, holdout (3 repeats each, order round-robin).

## Use it offline (no rover needed)

```
cd ~/projects/isaac-assets/sim2real_calib && source ../ros2env.sh
bash loop/staged_physics.sh real_runs/concrete_20261111_140923_from_v1/fit concrete
python3 loop/verify_params.py --surface concrete --calibrated surfaces/concrete_physics.yaml --combine-mode average \
    --real-from real_runs/concrete_20261111_140923_from_v1/holdout --tests T1_straight,T2_spin,T3_speed_sweep,T3b_top_speed,T4_arc,T5_stop,T6_spin_sweep,R1_straight_fb,R2_spin_rates,R3_arcs_slow,R4_arcs_fast,R5_nav_pattern
```

The rig the trials were recorded with is in `rig/` (grid + sticker calibration, the homography actually used, taught stations, loop config, command sequences).

## Session

* -
* -
* [features.csv (every trial)](features.csv)
* -

## Set: fit

### T1_straight  (3/3 repeats)

![T1_straight paths](fit/T1_straight/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T1_straight/rep1_annotated.mp4) | [mp4](fit/T1_straight/rep1.mp4) | [png](fit/T1_straight/rep1_card.png) | [csv](fit/T1_straight/rep1.csv) | 10.71 | lidar 1.5 cm |
| 2 | [mp4](fit/T1_straight/rep2_annotated.mp4) | [mp4](fit/T1_straight/rep2.mp4) | [png](fit/T1_straight/rep2_card.png) | [csv](fit/T1_straight/rep2.csv) | 11.12 | lidar (accept band) 2.3 cm |
| 3 | [mp4](fit/T1_straight/rep3_annotated.mp4) | [mp4](fit/T1_straight/rep3.mp4) | [png](fit/T1_straight/rep3_card.png) | [csv](fit/T1_straight/rep3.csv) | 10.82 | lidar (accept band) 2.9 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss * | m/s | 0.1528 | 0.004695 | 3 | 0.1545 | 0.1563 | 0.1474 |
| dist * | m | 0.5931 | 0.02843 | 3 | 0.5817 | 0.6255 | 0.5722 |
| tau_v * | s | 0.1585 | 0.1398 | 3 | 0.2679 | 0.2067 | 0.001 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.06577 | 0.05696 | 3 | 0.09794 | 0.09936 | 0 |
| coast_dist | m | 0.002756 | 0.002449 | 3 | 0.003585 | 0.004684 | 0 |
| v_ss_max | m/s | 0.1528 | 0.004695 | 3 | 0.1545 | 0.1563 | 0.1474 |
| v_k1 | m/s | 0.1526 | 0.005 | 3 | 0.1543 | 0.1563 | 0.1473 |
| v_ss_s0 | m/s | 0.1528 | 0.004695 | 3 | 0.1545 | 0.1563 | 0.1474 |
| w_k1 | rad/s | -0.02989 | 0.0262 | 3 | -0.0261 | -0.05778 | -0.005797 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T2_spin  (3/3 repeats)

![T2_spin paths](fit/T2_spin/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T2_spin/rep1_annotated.mp4) | [mp4](fit/T2_spin/rep1.mp4) | [png](fit/T2_spin/rep1_card.png) | [csv](fit/T2_spin/rep1.csv) | 10.34 | camera 2.3 cm |
| 2 | [mp4](fit/T2_spin/rep2_annotated.mp4) | [mp4](fit/T2_spin/rep2.mp4) | [png](fit/T2_spin/rep2_card.png) | [csv](fit/T2_spin/rep2.csv) | 10.73 | camera 2.4 cm |
| 3 | [mp4](fit/T2_spin/rep3_annotated.mp4) | [mp4](fit/T2_spin/rep3.mp4) | [png](fit/T2_spin/rep3_card.png) | [csv](fit/T2_spin/rep3.csv) | 10.82 | camera 1.2 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0.044 | 0.07622 | 3 | 0.132 | 0 | 0 |
| omega_mean * | rad/s | 0.2682 | 0.02092 | 3 | 0.2478 | 0.2672 | 0.2896 |
| omega_ss | rad/s | 0.2801 | 0.009198 | 3 | 0.2733 | 0.2765 | 0.2905 |
| dyaw * | rad | 2.145 | 0.1674 | 3 | 1.982 | 2.138 | 2.316 |
| tau_omega | s | 0.1149 | 0.1547 | 3 | 0.2936 | 0.02842 | 0.02275 |
| turn_walk * | m | 0.0439 | 0.01163 | 3 | 0.03538 | 0.05715 | 0.03919 |
| omega_max | rad/s | 0.2927 | 0.01362 | 3 | 0.2928 | 0.279 | 0.3063 |
| spin_coast_time | s | 0.03014 | 0.03644 | 3 | 0 | 0.07064 | 0.01977 |
| spin_coast_angle | rad | 0.005713 | 0.005054 | 3 | 0 | 0.0096 | 0.00754 |
| omega_s0 | rad/s | 0.2927 | 0.01362 | 3 | 0.2928 | 0.279 | 0.3063 |
| v_k1 | m/s | 4.847e-05 | 0.009513 | 3 | 0.005088 | -0.01092 | 0.005981 |
| w_k1 | rad/s | 0.2927 | 0.02 | 3 | 0.2928 | 0.279 | 0.3063 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T3_speed_sweep  (3/3 repeats)

![T3_speed_sweep paths](fit/T3_speed_sweep/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T3_speed_sweep/rep1_annotated.mp4) | [mp4](fit/T3_speed_sweep/rep1.mp4) | [png](fit/T3_speed_sweep/rep1_card.png) | [csv](fit/T3_speed_sweep/rep1.csv) | 11.24 | camera 1.2 cm |
| 2 | [mp4](fit/T3_speed_sweep/rep2_annotated.mp4) | [mp4](fit/T3_speed_sweep/rep2.mp4) | [png](fit/T3_speed_sweep/rep2_card.png) | [csv](fit/T3_speed_sweep/rep2.csv) | 10.88 | camera 1.5 cm |
| 3 | [mp4](fit/T3_speed_sweep/rep3_annotated.mp4) | [mp4](fit/T3_speed_sweep/rep3.mp4) | [png](fit/T3_speed_sweep/rep3_card.png) | [csv](fit/T3_speed_sweep/rep3.csv) | 10.62 | camera 0.7 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.1175 | 0.09023 | 3 | 0.0152 | 0.1857 | 0.1518 |
| dist | m | 0.1892 | 0.02576 | 3 | 0.1595 | 0.206 | 0.2021 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.01196 | 0.02072 | 3 | 0 | 0.03588 | 0 |
| coast_dist | m | 0.0003622 | 0.001 | 3 | 0 | 0.001087 | 0 |
| v_ss_max | m/s | 0.1685 | 0.01694 | 3 | 0.1682 | 0.1857 | 0.1518 |
| v_k1 | m/s | 0.05671 | 0.0199 | 3 | 0.05905 | 0.03575 | 0.07535 |
| v_k2 | m/s | 0.1138 | 0.01539 | 3 | 0.1269 | 0.09684 | 0.1177 |
| v_k3 | m/s | 0.1511 | 0.01839 | 3 | 0.1682 | 0.1534 | 0.1316 |
| v_k4 | m/s | 0.1167 | 0.09155 | 3 | 0.01284 | 0.1856 | 0.1518 |
| v_ss_s0 * | m/s | 0.0569 | 0.01991 | 3 | 0.05929 | 0.0359 | 0.07551 |
| v_ss_s1 * | m/s | 0.1139 | 0.01542 | 3 | 0.127 | 0.09688 | 0.1178 |
| v_ss_s2 * | m/s | 0.1511 | 0.01836 | 3 | 0.1682 | 0.1535 | 0.1317 |
| v_ss_s3 * | m/s | 0.1175 | 0.09023 | 3 | 0.0152 | 0.1857 | 0.1518 |
| w_k1 | rad/s | 0.009654 | 0.09585 | 3 | 0.038 | -0.09717 | 0.08813 |
| w_k2 | rad/s | 0.04849 | 0.04527 | 3 | 0.04174 | 0.006981 | 0.09676 |
| w_k3 | rad/s | 0.007788 | 0.02471 | 3 | -0.006071 | -0.006883 | 0.03632 |
| w_k4 | rad/s | 0.02035 | 0.02602 | 3 | 0.002223 | 0.05017 | 0.008647 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T3b_top_speed  (3/3 repeats)

![T3b_top_speed paths](fit/T3b_top_speed/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T3b_top_speed/rep1_annotated.mp4) | [mp4](fit/T3b_top_speed/rep1.mp4) | [png](fit/T3b_top_speed/rep1_card.png) | [csv](fit/T3b_top_speed/rep1.csv) | 11.31 | camera 1.5 cm |
| 2 | [mp4](fit/T3b_top_speed/rep2_annotated.mp4) | [mp4](fit/T3b_top_speed/rep2.mp4) | [png](fit/T3b_top_speed/rep2_card.png) | [csv](fit/T3b_top_speed/rep2.csv) | 11.04 | camera 0.8 cm |
| 3 | [mp4](fit/T3b_top_speed/rep3_annotated.mp4) | [mp4](fit/T3b_top_speed/rep3.mp4) | [png](fit/T3b_top_speed/rep3_card.png) | [csv](fit/T3b_top_speed/rep3.csv) | 10.74 | camera 1.9 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.528 | 0.03306 | 3 | 0.5156 | 0.503 | 0.5655 |
| dist | m | 0.4134 | 0.008268 | 3 | 0.4076 | 0.4164 | 0.4162 |
| tau_v | s | 0.06701 | 0.01461 | 3 | 0.06178 | 0.08351 | 0.05573 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1372 | 0.06215 | 3 | 0.1282 | 0.08008 | 0.2034 |
| coast_dist | m | 0.01421 | 0.008271 | 3 | 0.01123 | 0.007849 | 0.02356 |
| v_ss_max * | m/s | 0.5732 | 0.01439 | 3 | 0.5583 | 0.587 | 0.5744 |
| v_k1 | m/s | 0.2574 | 0.03153 | 3 | 0.2773 | 0.221 | 0.2738 |
| v_k3 | m/s | -0.2771 | 0.02716 | 3 | -0.2777 | -0.3039 | -0.2496 |
| v_k5 | m/s | 0.4566 | 0.04768 | 3 | 0.4032 | 0.4949 | 0.4718 |
| v_k7 | m/s | -0.4241 | 0.0155 | 3 | -0.4257 | -0.4078 | -0.4387 |
| v_k9 | m/s | 0.528 | 0.03305 | 3 | 0.5155 | 0.503 | 0.5654 |
| v_k11 | m/s | -0.5732 | 0.01441 | 3 | -0.5582 | -0.587 | -0.5744 |
| v_ss_s0 | m/s | 0.2574 | 0.03152 | 3 | 0.2773 | 0.2211 | 0.2738 |
| v_ss_s1 | m/s | 0.2771 | 0.02714 | 3 | 0.2777 | 0.3039 | 0.2497 |
| v_ss_s2 | m/s | 0.4567 | 0.0477 | 3 | 0.4032 | 0.4949 | 0.4718 |
| v_ss_s3 | m/s | 0.4242 | 0.0154 | 3 | 0.4257 | 0.4081 | 0.4388 |
| v_ss_s4 | m/s | 0.528 | 0.03306 | 3 | 0.5156 | 0.503 | 0.5655 |
| v_ss_s5 | m/s | 0.5732 | 0.01439 | 3 | 0.5583 | 0.587 | 0.5744 |
| w_k1 | rad/s | 0.01538 | 0.06342 | 3 | 0.05532 | 0.04858 | -0.05775 |
| w_k3 | rad/s | 0.04993 | 0.07433 | 3 | 0.03758 | 0.1297 | -0.01744 |
| w_k5 | rad/s | -0.01759 | 0.02336 | 3 | -0.01373 | -0.04264 | 0.003596 |
| w_k7 | rad/s | -0.03895 | 0.05761 | 3 | -0.1037 | 0.006737 | -0.01992 |
| w_k9 | rad/s | 0.05246 | 0.0662 | 3 | 0.02748 | 0.002387 | 0.1275 |
| w_k11 | rad/s | 0.003752 | 0.0429 | 3 | -0.03812 | 0.04761 | 0.001769 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T4_arc  (3/3 repeats)

![T4_arc paths](fit/T4_arc/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T4_arc/rep1_annotated.mp4) | [mp4](fit/T4_arc/rep1.mp4) | [png](fit/T4_arc/rep1_card.png) | [csv](fit/T4_arc/rep1.csv) | 11.15 | camera 2.5 cm |
| 2 | [mp4](fit/T4_arc/rep2_annotated.mp4) | [mp4](fit/T4_arc/rep2.mp4) | [png](fit/T4_arc/rep2_card.png) | [csv](fit/T4_arc/rep2.csv) | 11 | camera 2.2 cm |
| 3 | [mp4](fit/T4_arc/rep3_annotated.mp4) | [mp4](fit/T4_arc/rep3.mp4) | [png](fit/T4_arc/rep3_card.png) | [csv](fit/T4_arc/rep3.csv) | 10.76 | camera 2.6 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1283 | 0.08156 | 3 | 0.06874 | 0.2213 | 0.09501 |
| coast_dist | m | 0.005289 | 0.002633 | 3 | 0.002613 | 0.007877 | 0.005378 |
| arc_radius | m | 0.8204 | 0.2728 | 3 | 0.6047 | 0.7296 | 1.127 |
| v_k1 | m/s | 0.1151 | 0.005 | 3 | 0.1201 | 0.1106 | 0.1146 |
| w_k1 | rad/s | 0.1455 | 0.03482 | 3 | 0.1755 | 0.1536 | 0.1073 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T5_stop  (3/3 repeats)

![T5_stop paths](fit/T5_stop/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T5_stop/rep1_annotated.mp4) | [mp4](fit/T5_stop/rep1.mp4) | [png](fit/T5_stop/rep1_card.png) | [csv](fit/T5_stop/rep1.csv) | 11.28 | camera 1.2 cm |
| 2 | [mp4](fit/T5_stop/rep2_annotated.mp4) | [mp4](fit/T5_stop/rep2.mp4) | [png](fit/T5_stop/rep2_card.png) | [csv](fit/T5_stop/rep2.csv) | 10.96 | camera 1.3 cm |
| 3 | [mp4](fit/T5_stop/rep3_annotated.mp4) | [mp4](fit/T5_stop/rep3.mp4) | [png](fit/T5_stop/rep3_card.png) | [csv](fit/T5_stop/rep3.csv) | 10.7 | camera 1.4 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.1764 | 0.0107 | 3 | 0.1802 | 0.1643 | 0.1847 |
| dist | m | 0.5453 | 0.02022 | 3 | 0.5661 | 0.5258 | 0.544 |
| tau_v | s | 0.08726 | 0.1141 | 3 | 0.001 | 0.04409 | 0.2167 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time * | s | 0.1229 | 0.03261 | 3 | 0.116 | 0.1585 | 0.09436 |
| coast_dist * | m | 0.008518 | 0.002816 | 3 | 0.006102 | 0.01161 | 0.007842 |
| v_ss_max | m/s | 0.1764 | 0.0107 | 3 | 0.1802 | 0.1643 | 0.1847 |
| v_k1 | m/s | 0.1764 | 0.01066 | 3 | 0.1802 | 0.1643 | 0.1846 |
| v_ss_s0 | m/s | 0.1764 | 0.0107 | 3 | 0.1802 | 0.1643 | 0.1847 |
| w_k1 | rad/s | 0.02398 | 0.0771 | 3 | 0.03679 | 0.09387 | -0.05872 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T6_spin_sweep  (3/3 repeats)

![T6_spin_sweep paths](fit/T6_spin_sweep/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/T6_spin_sweep/rep1_annotated.mp4) | [mp4](fit/T6_spin_sweep/rep1.mp4) | [png](fit/T6_spin_sweep/rep1_card.png) | [csv](fit/T6_spin_sweep/rep1.csv) | 11.24 | camera 0.5 cm |
| 2 | [mp4](fit/T6_spin_sweep/rep2_annotated.mp4) | [mp4](fit/T6_spin_sweep/rep2.mp4) | [png](fit/T6_spin_sweep/rep2_card.png) | [csv](fit/T6_spin_sweep/rep2.csv) | 10.96 | camera 1.5 cm |
| 3 | [mp4](fit/T6_spin_sweep/rep3_annotated.mp4) | [mp4](fit/T6_spin_sweep/rep3.mp4) | [png](fit/T6_spin_sweep/rep3_card.png) | [csv](fit/T6_spin_sweep/rep3.csv) | 10.67 | camera 1.6 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0.4235 | 0.7095 | 3 | 0.01096 | 0.01681 | 1.243 |
| omega_mean | rad/s | 0.06682 | 0.06334 | 3 | 0.02975 | 0.14 | 0.03076 |
| omega_ss | rad/s | 0.08611 | 0.05486 | 3 | 0.0676 | 0.1478 | 0.04291 |
| dyaw | rad | 0.1336 | 0.1267 | 3 | 0.05951 | 0.2799 | 0.06152 |
| tau_omega | s | 0.001 | 0.001 | 3 | 0.001 | 0.001 | 0.001 |
| turn_walk | m | 0.00601 | 0.005175 | 3 | 0.0119 | 0.002207 | 0.003922 |
| omega_max | rad/s | 0.7318 | 0.06739 | 3 | 0.7952 | 0.661 | 0.7391 |
| spin_coast_time | s | 0.02072 | 0.03588 | 3 | 0 | 0 | 0.06215 |
| spin_coast_angle | rad | 0.004523 | 0.007835 | 3 | 0 | 0 | 0.01357 |
| omega_s0 * | rad/s | 0.1163 | 0.05185 | 3 | 0.1004 | 0.1742 | 0.07421 |
| omega_s1 * | rad/s | 0.3735 | 0.08084 | 3 | 0.4325 | 0.4066 | 0.2814 |
| omega_s2 * | rad/s | 0.495 | 0.04338 | 3 | 0.4796 | 0.4614 | 0.544 |
| omega_s3 * | rad/s | 0.7318 | 0.06739 | 3 | 0.7952 | 0.661 | 0.7391 |
| v_k1 | m/s | -0.001475 | 0.005 | 3 | -0.001146 | -0.002336 | -0.000943 |
| v_k2 | m/s | -0.004861 | 0.005 | 3 | -0.001914 | -0.01042 | -0.002252 |
| v_k3 | m/s | -0.02776 | 0.006081 | 3 | -0.03476 | -0.02468 | -0.02383 |
| v_k4 | m/s | -0.0155 | 0.008656 | 3 | -0.01484 | -0.0072 | -0.02447 |
| w_k1 | rad/s | 0.1163 | 0.05185 | 3 | 0.1004 | 0.1742 | 0.07421 |
| w_k2 | rad/s | 0.3735 | 0.08084 | 3 | 0.4325 | 0.4066 | 0.2814 |
| w_k3 | rad/s | 0.495 | 0.04338 | 3 | 0.4796 | 0.4614 | 0.544 |
| w_k4 | rad/s | 0.7318 | 0.06739 | 3 | 0.7952 | 0.661 | 0.7391 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R1_straight_fb  (3/3 repeats)

![R1_straight_fb paths](fit/R1_straight_fb/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/R1_straight_fb/rep1_annotated.mp4) | [mp4](fit/R1_straight_fb/rep1.mp4) | [png](fit/R1_straight_fb/rep1_card.png) | [csv](fit/R1_straight_fb/rep1.csv) | 10.93 | camera 0.9 cm |
| 2 | [mp4](fit/R1_straight_fb/rep2_annotated.mp4) | [mp4](fit/R1_straight_fb/rep2.mp4) | [png](fit/R1_straight_fb/rep2_card.png) | [csv](fit/R1_straight_fb/rep2.csv) | 10.76 | camera 0.6 cm |
| 3 | [mp4](fit/R1_straight_fb/rep3_annotated.mp4) | [mp4](fit/R1_straight_fb/rep3.mp4) | [png](fit/R1_straight_fb/rep3_card.png) | [csv](fit/R1_straight_fb/rep3.csv) | 10.68 | camera 3.5 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.09323 | 0.01951 | 3 | 0.09635 | 0.07234 | 0.111 |
| dist | m | 0.2299 | 0.03408 | 3 | 0.2085 | 0.212 | 0.2692 |
| tau_v | s | 0.1994 | 0.1706 | 3 | 0.3961 | 0.1117 | 0.09049 |
| t_lat | s | 0.00645 | 0.01117 | 3 | 0.01935 | 0 | 0 |
| coast_time | s | 0.06635 | 0.04125 | 3 | 0.05883 | 0.02938 | 0.1109 |
| coast_dist | m | 0.002196 | 0.002472 | 3 | 0.0006113 | 0.000933 | 0.005044 |
| v_ss_max | m/s | 0.2634 | 0.03002 | 3 | 0.2935 | 0.2335 | 0.2632 |
| v_k1 * | m/s | 0.09314 | 0.01941 | 3 | 0.09635 | 0.07233 | 0.1108 |
| v_k3 * | m/s | -0.09021 | 0.007372 | 3 | -0.0987 | -0.08656 | -0.08538 |
| v_k5 * | m/s | 0.1804 | 0.005 | 3 | 0.1829 | 0.1783 | 0.1799 |
| v_k7 * | m/s | -0.1972 | 0.01046 | 3 | -0.2057 | -0.2003 | -0.1855 |
| v_k9 * | m/s | 0.2531 | 0.03492 | 3 | 0.2934 | 0.2334 | 0.2325 |
| v_k11 * | m/s | -0.2413 | 0.03201 | 3 | -0.2562 | -0.2045 | -0.2631 |
| v_ss_s0 | m/s | 0.09323 | 0.01951 | 3 | 0.09635 | 0.07234 | 0.111 |
| v_ss_s1 | m/s | 0.09029 | 0.007448 | 3 | 0.09887 | 0.08656 | 0.08545 |
| v_ss_s2 | m/s | 0.1804 | 0.003608 | 3 | 0.1829 | 0.1784 | 0.18 |
| v_ss_s3 | m/s | 0.1972 | 0.01045 | 3 | 0.2058 | 0.2003 | 0.1856 |
| v_ss_s4 | m/s | 0.2532 | 0.0349 | 3 | 0.2935 | 0.2335 | 0.2326 |
| v_ss_s5 | m/s | 0.2413 | 0.03195 | 3 | 0.2562 | 0.2047 | 0.2632 |
| w_k1 * | rad/s | -0.01191 | 0.02 | 3 | -0.01927 | -0.01651 | 6.387e-05 |
| w_k3 * | rad/s | -0.0396 | 0.05542 | 3 | -0.08711 | -0.05296 | 0.02128 |
| w_k5 * | rad/s | 0.01959 | 0.02224 | 3 | -0.005933 | 0.02989 | 0.03479 |
| w_k7 * | rad/s | 0.007864 | 0.0291 | 3 | -0.008106 | 0.04145 | -0.00975 |
| w_k9 * | rad/s | -0.03425 | 0.05074 | 3 | -0.0001411 | -0.09256 | -0.01005 |
| w_k11 * | rad/s | -0.02943 | 0.1013 | 3 | -0.1356 | -0.01888 | 0.06622 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R2_spin_rates  (3/3 repeats)

![R2_spin_rates paths](fit/R2_spin_rates/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/R2_spin_rates/rep1_annotated.mp4) | [mp4](fit/R2_spin_rates/rep1.mp4) | [png](fit/R2_spin_rates/rep1_card.png) | [csv](fit/R2_spin_rates/rep1.csv) | 11.21 | camera 0.5 cm |
| 2 | [mp4](fit/R2_spin_rates/rep2_annotated.mp4) | [mp4](fit/R2_spin_rates/rep2.mp4) | [png](fit/R2_spin_rates/rep2_card.png) | [csv](fit/R2_spin_rates/rep2.csv) | 10.84 | camera 2.1 cm |
| 3 | [mp4](fit/R2_spin_rates/rep3_annotated.mp4) | [mp4](fit/R2_spin_rates/rep3.mp4) | [png](fit/R2_spin_rates/rep3_card.png) | [csv](fit/R2_spin_rates/rep3.csv) | 10.33 | camera 2.4 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0.2052 | 0.3542 | 3 | 0.6142 | 0 | 0.00132 |
| omega_mean | rad/s | 0.1561 | 0.05206 | 3 | 0.09599 | 0.188 | 0.1842 |
| omega_ss | rad/s | 0.1578 | 0.05194 | 3 | 0.1143 | 0.1437 | 0.2153 |
| dyaw | rad | 0.4682 | 0.1562 | 3 | 0.288 | 0.564 | 0.5525 |
| tau_omega | s | 0.1912 | 0.3294 | 3 | 0.5716 | 0.001 | 0.001 |
| turn_walk | m | 0.01494 | 0.01335 | 3 | 0.003011 | 0.02936 | 0.01245 |
| omega_max | rad/s | 0.5089 | 0.01917 | 3 | 0.5012 | 0.5307 | 0.4947 |
| spin_coast_time | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| spin_coast_angle | rad | 0 | 0.001 | 3 | 0 | 0 | 0 |
| omega_s0 | rad/s | 0.1823 | 0.04626 | 3 | 0.1308 | 0.1956 | 0.2204 |
| omega_s1 | rad/s | 0.2041 | 0.06504 | 3 | 0.1291 | 0.2442 | 0.2391 |
| omega_s2 | rad/s | 0.2728 | 0.1133 | 3 | 0.3215 | 0.3535 | 0.1432 |
| omega_s3 | rad/s | 0.221 | 0.0352 | 3 | 0.2604 | 0.2098 | 0.1927 |
| omega_s4 | rad/s | 0.3381 | 0.02542 | 3 | 0.3651 | 0.3146 | 0.3347 |
| omega_s5 | rad/s | 0.4703 | 0.04734 | 3 | 0.5012 | 0.4938 | 0.4158 |
| omega_s6 | rad/s | 0.4797 | 0.01748 | 3 | 0.484 | 0.4605 | 0.4947 |
| omega_s7 | rad/s | 0.3997 | 0.1215 | 3 | 0.3778 | 0.5307 | 0.2905 |
| v_k1 | m/s | -0.0005809 | 0.008812 | 3 | -0.003432 | -0.007615 | 0.009304 |
| v_k3 | m/s | -0.00281 | 0.005 | 3 | -0.0007458 | -0.0001919 | -0.007492 |
| v_k5 | m/s | -0.00555 | 0.01002 | 3 | -0.01415 | -0.00795 | 0.005451 |
| v_k7 | m/s | 0.002134 | 0.005 | 3 | 0.002088 | 0.002198 | 0.002116 |
| v_k9 | m/s | -0.01859 | 0.009057 | 3 | -0.009955 | -0.0178 | -0.02802 |
| v_k11 | m/s | -0.005846 | 0.006866 | 3 | -0.003145 | -0.0007422 | -0.01365 |
| v_k13 | m/s | -0.01211 | 0.01493 | 3 | -0.009583 | -0.02813 | 0.001397 |
| v_k15 | m/s | -0.003758 | 0.007066 | 3 | -0.00843 | 0.004371 | -0.007216 |
| w_k1 * | rad/s | 0.1823 | 0.04626 | 3 | 0.1308 | 0.1956 | 0.2204 |
| w_k3 * | rad/s | -0.2041 | 0.06504 | 3 | -0.1291 | -0.2442 | -0.2391 |
| w_k5 * | rad/s | 0.2728 | 0.1133 | 3 | 0.3215 | 0.3535 | 0.1432 |
| w_k7 * | rad/s | -0.221 | 0.0352 | 3 | -0.2604 | -0.2098 | -0.1927 |
| w_k9 * | rad/s | 0.3381 | 0.02542 | 3 | 0.3651 | 0.3146 | 0.3347 |
| w_k11 * | rad/s | -0.4703 | 0.04734 | 3 | -0.5012 | -0.4938 | -0.4158 |
| w_k13 * | rad/s | 0.4797 | 0.02 | 3 | 0.484 | 0.4605 | 0.4947 |
| w_k15 * | rad/s | -0.3997 | 0.1215 | 3 | -0.3778 | -0.5307 | -0.2905 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R3_arcs_slow  (3/3 repeats)

![R3_arcs_slow paths](fit/R3_arcs_slow/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/R3_arcs_slow/rep1_annotated.mp4) | [mp4](fit/R3_arcs_slow/rep1.mp4) | [png](fit/R3_arcs_slow/rep1_card.png) | [csv](fit/R3_arcs_slow/rep1.csv) | 11.18 | camera 2.7 cm |
| 2 | [mp4](fit/R3_arcs_slow/rep2_annotated.mp4) | [mp4](fit/R3_arcs_slow/rep2.mp4) | [png](fit/R3_arcs_slow/rep2_card.png) | [csv](fit/R3_arcs_slow/rep2.csv) | 10.9 | camera 2.1 cm |
| 3 | [mp4](fit/R3_arcs_slow/rep3_annotated.mp4) | [mp4](fit/R3_arcs_slow/rep3.mp4) | [png](fit/R3_arcs_slow/rep3_card.png) | [csv](fit/R3_arcs_slow/rep3.csv) | 11.62 | camera 3.1 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.05014 | 0.01925 | 3 | 0.07232 | 0.04035 | 0.03775 |
| coast_dist | m | 0.001092 | 0.0011 | 3 | 0.002354 | 0.0005808 | 0.0003418 |
| arc_radius | m | 2.386 | 0.7836 | 3 | 2.184 | 1.723 | 3.251 |
| v_k1 * | m/s | 0.1204 | 0.0122 | 3 | 0.1337 | 0.1097 | 0.1179 |
| v_k3 * | m/s | -0.1057 | 0.007494 | 3 | -0.1005 | -0.1022 | -0.1143 |
| v_k5 * | m/s | 0.0966 | 0.01418 | 3 | 0.1121 | 0.08426 | 0.09343 |
| v_k7 * | m/s | -0.1087 | 0.007301 | 3 | -0.1099 | -0.1009 | -0.1154 |
| v_k9 * | m/s | 0.1082 | 0.01322 | 3 | 0.1235 | 0.1 | 0.1012 |
| v_k11 * | m/s | -0.115 | 0.0113 | 3 | -0.1268 | -0.114 | -0.1043 |
| v_k13 * | m/s | 0.1026 | 0.005423 | 3 | 0.09739 | 0.1022 | 0.1082 |
| v_k15 * | m/s | -0.1163 | 0.01217 | 3 | -0.1065 | -0.1299 | -0.1124 |
| v_k17 * | m/s | 0.1083 | 0.006918 | 3 | 0.102 | 0.1157 | 0.1071 |
| v_k19 * | m/s | -0.1227 | 0.008811 | 3 | -0.1241 | -0.1133 | -0.1308 |
| v_k21 * | m/s | 0.1213 | 0.007919 | 3 | 0.1304 | 0.1165 | 0.1169 |
| v_k23 * | m/s | -0.1149 | 0.009699 | 3 | -0.1046 | -0.1162 | -0.1239 |
| w_k1 * | rad/s | -0.001861 | 0.04741 | 3 | 0.02281 | 0.02813 | -0.05652 |
| w_k3 * | rad/s | -0.1112 | 0.03056 | 3 | -0.1319 | -0.07614 | -0.1257 |
| w_k5 * | rad/s | 0.1158 | 0.1065 | 3 | 0.1759 | 0.1787 | -0.007108 |
| w_k7 * | rad/s | -0.193 | 0.0678 | 3 | -0.2162 | -0.1166 | -0.2461 |
| w_k9 * | rad/s | 0.2406 | 0.07959 | 3 | 0.3187 | 0.2436 | 0.1596 |
| w_k11 * | rad/s | -0.1978 | 0.03413 | 3 | -0.2308 | -0.1627 | -0.1998 |
| w_k13 * | rad/s | -0.02889 | 0.05533 | 3 | -0.09162 | 0.01297 | -0.008017 |
| w_k15 * | rad/s | 0.08271 | 0.04313 | 3 | 0.1161 | 0.03403 | 0.09796 |
| w_k17 * | rad/s | -0.1441 | 0.05425 | 3 | -0.15 | -0.08714 | -0.1951 |
| w_k19 * | rad/s | 0.1672 | 0.09072 | 3 | 0.2 | 0.06458 | 0.2369 |
| w_k21 * | rad/s | -0.1571 | 0.05878 | 3 | -0.1241 | -0.225 | -0.1223 |
| w_k23 * | rad/s | 0.2226 | 0.02597 | 3 | 0.2153 | 0.2514 | 0.201 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R4_arcs_fast  (3/3 repeats)

![R4_arcs_fast paths](fit/R4_arcs_fast/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/R4_arcs_fast/rep1_annotated.mp4) | [mp4](fit/R4_arcs_fast/rep1.mp4) | [png](fit/R4_arcs_fast/rep1_card.png) | [csv](fit/R4_arcs_fast/rep1.csv) | 10.87 | camera 1.1 cm |
| 2 | [mp4](fit/R4_arcs_fast/rep2_annotated.mp4) | [mp4](fit/R4_arcs_fast/rep2.mp4) | [png](fit/R4_arcs_fast/rep2_card.png) | [csv](fit/R4_arcs_fast/rep2.csv) | 10.69 | camera 3.1 cm |
| 3 | [mp4](fit/R4_arcs_fast/rep3_annotated.mp4) | [mp4](fit/R4_arcs_fast/rep3.mp4) | [png](fit/R4_arcs_fast/rep3_card.png) | [csv](fit/R4_arcs_fast/rep3.csv) | 11.31 | camera 1.2 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1345 | 0.002691 | 3 | 0.1337 | 0.1365 | 0.1334 |
| coast_dist | m | 0.01021 | 0.001394 | 3 | 0.0118 | 0.009649 | 0.00918 |
| arc_radius | m | 3.52 | 1.216 | 3 | 3.966 | 2.144 | 4.45 |
| v_k1 * | m/s | 0.2584 | 0.02606 | 3 | 0.2883 | 0.2468 | 0.2402 |
| v_k3 * | m/s | -0.2491 | 0.01238 | 3 | -0.237 | -0.2617 | -0.2487 |
| v_k5 * | m/s | 0.1855 | 0.005 | 3 | 0.1843 | 0.1857 | 0.1865 |
| v_k7 * | m/s | -0.1944 | 0.005269 | 3 | -0.1962 | -0.1885 | -0.1986 |
| v_k9 * | m/s | 0.1872 | 0.02415 | 3 | 0.214 | 0.1804 | 0.1671 |
| v_k11 * | m/s | -0.1998 | 0.006815 | 3 | -0.1938 | -0.2072 | -0.1985 |
| v_k13 * | m/s | 0.2499 | 0.01172 | 3 | 0.2384 | 0.2493 | 0.2618 |
| v_k15 * | m/s | -0.2617 | 0.01075 | 3 | -0.2659 | -0.2697 | -0.2495 |
| v_k17 * | m/s | 0.1957 | 0.01086 | 3 | 0.2017 | 0.2023 | 0.1832 |
| v_k19 * | m/s | -0.1952 | 0.005 | 3 | -0.1997 | -0.1946 | -0.1914 |
| v_k21 * | m/s | 0.1914 | 0.02418 | 3 | 0.1824 | 0.2188 | 0.173 |
| v_k23 * | m/s | -0.2094 | 0.01615 | 3 | -0.1936 | -0.2259 | -0.2088 |
| w_k1 * | rad/s | 0.03309 | 0.0824 | 3 | -0.02725 | 0.127 | -0.000445 |
| w_k3 * | rad/s | -0.0269 | 0.09584 | 3 | 0.07676 | -0.04517 | -0.1123 |
| w_k5 * | rad/s | 0.04647 | 0.02426 | 3 | 0.06344 | 0.01869 | 0.05729 |
| w_k7 * | rad/s | -0.02274 | 0.02777 | 3 | 0.007948 | -0.03002 | -0.04614 |
| w_k9 * | rad/s | 0.3184 | 0.05353 | 3 | 0.312 | 0.3748 | 0.2683 |
| w_k11 * | rad/s | -0.2907 | 0.03181 | 3 | -0.2586 | -0.2914 | -0.3222 |
| w_k13 * | rad/s | -0.02281 | 0.02 | 3 | -0.02913 | -0.02834 | -0.01096 |
| w_k15 * | rad/s | 0.03652 | 0.04207 | 3 | 0.08038 | -0.003503 | 0.0327 |
| w_k17 * | rad/s | -0.08979 | 0.07615 | 3 | -0.06564 | -0.02864 | -0.1751 |
| w_k19 * | rad/s | 0.08986 | 0.06262 | 3 | 0.03546 | 0.1583 | 0.07581 |
| w_k21 * | rad/s | -0.3573 | 0.1556 | 3 | -0.5355 | -0.2486 | -0.2876 |
| w_k23 * | rad/s | 0.2594 | 0.02 | 3 | 0.2558 | 0.2542 | 0.2683 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R5_nav_pattern  (3/3 repeats)

![R5_nav_pattern paths](fit/R5_nav_pattern/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](fit/R5_nav_pattern/rep1_annotated.mp4) | [mp4](fit/R5_nav_pattern/rep1.mp4) | [png](fit/R5_nav_pattern/rep1_card.png) | [csv](fit/R5_nav_pattern/rep1.csv) | 11.01 | camera 2.0 cm |
| 2 | [mp4](fit/R5_nav_pattern/rep2_annotated.mp4) | [mp4](fit/R5_nav_pattern/rep2.mp4) | [png](fit/R5_nav_pattern/rep2_card.png) | [csv](fit/R5_nav_pattern/rep2.csv) | 10.49 | camera 1.4 cm |
| 3 | [mp4](fit/R5_nav_pattern/rep3_annotated.mp4) | [mp4](fit/R5_nav_pattern/rep3.mp4) | [png](fit/R5_nav_pattern/rep3_card.png) | [csv](fit/R5_nav_pattern/rep3.csv) | 11.39 | camera 2.9 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.2204 | 0.02818 | 3 | 0.2529 | 0.2062 | 0.2023 |
| dist | m | 0.2355 | 0.01523 | 3 | 0.2382 | 0.2192 | 0.2493 |
| t_lat | s | 0.1936 | 0.3352 | 3 | 0 | 0.5807 | 0 |
| coast_time | s | 0.09339 | 0.08062 | 3 | 0.1858 | 0.05689 | 0.03747 |
| coast_dist | m | 0.004657 | 0.00629 | 3 | 0.01191 | 0.001321 | 0.0007376 |
| v_ss_max | m/s | 0.2509 | 0.01407 | 3 | 0.2529 | 0.2359 | 0.2638 |
| omega_mean | rad/s | 0.2829 | 0.1458 | 3 | 0.3043 | 0.1276 | 0.4169 |
| omega_ss | rad/s | 0.3222 | 0.01749 | 3 | 0.3404 | 0.3207 | 0.3055 |
| dyaw | rad | 0.3395 | 0.175 | 3 | 0.3652 | 0.1531 | 0.5003 |
| tau_omega | s | 0.2779 | 0.4796 | 3 | 0.001 | 0.8317 | 0.001 |
| turn_walk | m | 0.008452 | 0.002174 | 3 | 0.009855 | 0.009554 | 0.005948 |
| omega_max | rad/s | 0.3717 | 0.07975 | 3 | 0.4049 | 0.4296 | 0.2808 |
| spin_coast_time | s | 0.01021 | 0.01768 | 3 | 0 | 0.03063 | 0 |
| spin_coast_angle | rad | 0.0006433 | 0.001114 | 3 | 0 | 0.00193 | 0 |
| arc_radius | m | 1.257 | 0.4581 | 3 | 1.431 | 0.7374 | 1.603 |
| omega_s0 | rad/s | 0.3201 | 0.0423 | 3 | 0.3648 | 0.3147 | 0.2808 |
| omega_s1 | rad/s | 0.3519 | 0.1138 | 3 | 0.4049 | 0.4296 | 0.2213 |
| v_k1 * | m/s | 0.01688 | 0.0127 | 3 | 0.02957 | 0.01689 | 0.004177 |
| v_k2 * | m/s | 0.1852 | 0.006742 | 3 | 0.1925 | 0.1792 | 0.1839 |
| v_k3 * | m/s | 0.2204 | 0.02824 | 3 | 0.2529 | 0.2061 | 0.2021 |
| v_k4 * | m/s | 0.1596 | 0.03384 | 3 | 0.1468 | 0.198 | 0.134 |
| v_k6 * | m/s | -0.1462 | 0.02068 | 3 | -0.1465 | -0.1254 | -0.1667 |
| v_k7 * | m/s | -0.2464 | 0.0152 | 3 | -0.2395 | -0.2359 | -0.2638 |
| v_k8 * | m/s | -0.2115 | 0.02371 | 3 | -0.2317 | -0.2175 | -0.1854 |
| v_k9 * | m/s | 0.00486 | 0.0162 | 3 | -0.01021 | 0.022 | 0.002787 |
| v_ss_s0 | m/s | 0.2204 | 0.02818 | 3 | 0.2529 | 0.2062 | 0.2023 |
| v_ss_s1 | m/s | 0.2464 | 0.01519 | 3 | 0.2395 | 0.2359 | 0.2638 |
| w_k1 * | rad/s | 0.3201 | 0.0423 | 3 | 0.3648 | 0.3147 | 0.2808 |
| w_k2 * | rad/s | 0.1305 | 0.05355 | 3 | 0.116 | 0.1899 | 0.08576 |
| w_k3 * | rad/s | 0.05952 | 0.108 | 3 | 0.1799 | -0.02873 | 0.02736 |
| w_k4 * | rad/s | -0.2226 | 0.05534 | 3 | -0.2357 | -0.1619 | -0.2703 |
| w_k6 * | rad/s | 0.09906 | 0.03611 | 3 | 0.1045 | 0.06054 | 0.1322 |
| w_k7 * | rad/s | 0.01123 | 0.02 | 3 | 0.01213 | 0.007854 | 0.01372 |
| w_k8 * | rad/s | -0.1495 | 0.02 | 3 | -0.1706 | -0.1337 | -0.1443 |
| w_k9 * | rad/s | -0.3519 | 0.1138 | 3 | -0.4049 | -0.4296 | -0.2213 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

## Set: holdout

### T1_straight  (3/3 repeats)

![T1_straight paths](holdout/T1_straight/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T1_straight/rep1_annotated.mp4) | [mp4](holdout/T1_straight/rep1.mp4) | [png](holdout/T1_straight/rep1_card.png) | [csv](holdout/T1_straight/rep1.csv) | 11.5 | lidar 0.3 cm |
| 2 | [mp4](holdout/T1_straight/rep2_annotated.mp4) | [mp4](holdout/T1_straight/rep2.mp4) | [png](holdout/T1_straight/rep2_card.png) | [csv](holdout/T1_straight/rep2.csv) | 11.25 | lidar (accept band) 2.3 cm |
| 3 | [mp4](holdout/T1_straight/rep3_annotated.mp4) | [mp4](holdout/T1_straight/rep3.mp4) | [png](holdout/T1_straight/rep3_card.png) | [csv](holdout/T1_straight/rep3.csv) | 10.74 | lidar (accept band) 2.3 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss * | m/s | 0.1414 | 0.01675 | 3 | 0.1367 | 0.1274 | 0.1599 |
| dist * | m | 0.5705 | 0.05257 | 3 | 0.5454 | 0.5353 | 0.631 |
| tau_v * | s | 0.09017 | 0.07723 | 3 | 0.1333 | 0.1362 | 0.001 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1048 | 0.06987 | 3 | 0.02512 | 0.1555 | 0.1338 |
| coast_dist | m | 0.005092 | 0.004024 | 3 | 0.0004472 | 0.007533 | 0.007295 |
| v_ss_max | m/s | 0.1414 | 0.01675 | 3 | 0.1367 | 0.1274 | 0.1599 |
| v_k1 | m/s | 0.1412 | 0.01656 | 3 | 0.1366 | 0.1274 | 0.1596 |
| v_ss_s0 | m/s | 0.1414 | 0.01675 | 3 | 0.1367 | 0.1274 | 0.1599 |
| w_k1 | rad/s | 0.01751 | 0.06065 | 3 | 0.06365 | 0.04008 | -0.05119 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T2_spin  (3/3 repeats)

![T2_spin paths](holdout/T2_spin/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T2_spin/rep1_annotated.mp4) | [mp4](holdout/T2_spin/rep1.mp4) | [png](holdout/T2_spin/rep1_card.png) | [csv](holdout/T2_spin/rep1.csv) | 11.17 | camera 0.4 cm |
| 2 | [mp4](holdout/T2_spin/rep2_annotated.mp4) | [mp4](holdout/T2_spin/rep2.mp4) | [png](holdout/T2_spin/rep2_card.png) | [csv](holdout/T2_spin/rep2.csv) | 11.21 | camera 1.5 cm |
| 3 | [mp4](holdout/T2_spin/rep3_annotated.mp4) | [mp4](holdout/T2_spin/rep3.mp4) | [png](holdout/T2_spin/rep3_card.png) | [csv](holdout/T2_spin/rep3.csv) | 10.78 | camera 2.2 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| omega_mean * | rad/s | 0.261 | 0.0119 | 3 | 0.2616 | 0.2725 | 0.2488 |
| omega_ss | rad/s | 0.2501 | 0.04181 | 3 | 0.2054 | 0.2565 | 0.2882 |
| dyaw * | rad | 2.088 | 0.09517 | 3 | 2.093 | 2.18 | 1.99 |
| tau_omega | s | 0.001 | 0.001 | 3 | 0.001 | 0.001 | 0.001 |
| turn_walk * | m | 0.05312 | 0.02748 | 3 | 0.08456 | 0.03368 | 0.04113 |
| omega_max | rad/s | 0.263 | 0.05612 | 3 | 0.1982 | 0.2966 | 0.2942 |
| spin_coast_time | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| spin_coast_angle | rad | 0 | 0.001 | 3 | 0 | 0 | 0 |
| omega_s0 | rad/s | 0.263 | 0.05612 | 3 | 0.1982 | 0.2966 | 0.2942 |
| v_k1 | m/s | -0.008201 | 0.00729 | 3 | -0.007 | -0.001586 | -0.01602 |
| w_k1 | rad/s | 0.263 | 0.05612 | 3 | 0.1982 | 0.2966 | 0.2942 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T3_speed_sweep  (3/3 repeats)

![T3_speed_sweep paths](holdout/T3_speed_sweep/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T3_speed_sweep/rep1_annotated.mp4) | [mp4](holdout/T3_speed_sweep/rep1.mp4) | [png](holdout/T3_speed_sweep/rep1_card.png) | [csv](holdout/T3_speed_sweep/rep1.csv) | 11.46 | camera 1.3 cm |
| 2 | [mp4](holdout/T3_speed_sweep/rep2_annotated.mp4) | [mp4](holdout/T3_speed_sweep/rep2.mp4) | [png](holdout/T3_speed_sweep/rep2_card.png) | [csv](holdout/T3_speed_sweep/rep2.csv) | 11.02 | camera 2.0 cm |
| 3 | [mp4](holdout/T3_speed_sweep/rep3_annotated.mp4) | [mp4](holdout/T3_speed_sweep/rep3.mp4) | [png](holdout/T3_speed_sweep/rep3_card.png) | [csv](holdout/T3_speed_sweep/rep3.csv) | 10.76 | camera 2.3 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.199 | 0.00398 | 3 | 0.2009 | 0.1986 | 0.1976 |
| dist | m | 0.2216 | 0.005611 | 3 | 0.2263 | 0.223 | 0.2154 |
| t_lat | s | 0.00075 | 0.001299 | 3 | 0 | 0 | 0.00225 |
| coast_time | s | 0.08221 | 0.07154 | 3 | 0 | 0.1303 | 0.1163 |
| coast_dist | m | 0.004883 | 0.004788 | 3 | 0 | 0.009569 | 0.00508 |
| v_ss_max | m/s | 0.199 | 0.00398 | 3 | 0.2009 | 0.1986 | 0.1976 |
| v_k1 | m/s | 0.05637 | 0.0209 | 3 | 0.05522 | 0.03608 | 0.07782 |
| v_k2 | m/s | 0.09531 | 0.009513 | 3 | 0.0894 | 0.1063 | 0.09026 |
| v_k3 | m/s | 0.1412 | 0.0116 | 3 | 0.1481 | 0.1278 | 0.1477 |
| v_k4 | m/s | 0.1988 | 0.005 | 3 | 0.2008 | 0.1985 | 0.1972 |
| v_ss_s0 * | m/s | 0.05653 | 0.02107 | 3 | 0.05522 | 0.03614 | 0.07823 |
| v_ss_s1 * | m/s | 0.09547 | 0.00948 | 3 | 0.08966 | 0.1064 | 0.09035 |
| v_ss_s2 * | m/s | 0.1413 | 0.01145 | 3 | 0.1481 | 0.1281 | 0.1477 |
| v_ss_s3 * | m/s | 0.199 | 0.00398 | 3 | 0.2009 | 0.1986 | 0.1976 |
| w_k1 | rad/s | 0.09491 | 0.1396 | 3 | 0.234 | -0.04523 | 0.09597 |
| w_k2 | rad/s | 0.0182 | 0.03217 | 3 | -0.0001888 | 0.05534 | -0.0005468 |
| w_k3 | rad/s | -0.03254 | 0.02685 | 3 | -0.05733 | -0.03627 | -0.004017 |
| w_k4 | rad/s | 0.003512 | 0.03905 | 3 | -0.02311 | -0.01469 | 0.04834 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T3b_top_speed  (3/3 repeats)

![T3b_top_speed paths](holdout/T3b_top_speed/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T3b_top_speed/rep1_annotated.mp4) | [mp4](holdout/T3b_top_speed/rep1.mp4) | [png](holdout/T3b_top_speed/rep1_card.png) | [csv](holdout/T3b_top_speed/rep1.csv) | 11.2 | camera 0.7 cm |
| 2 | [mp4](holdout/T3b_top_speed/rep2_annotated.mp4) | [mp4](holdout/T3b_top_speed/rep2.mp4) | [png](holdout/T3b_top_speed/rep2_card.png) | [csv](holdout/T3b_top_speed/rep2.csv) | 11.2 | camera 1.1 cm |
| 3 | [mp4](holdout/T3b_top_speed/rep3_annotated.mp4) | [mp4](holdout/T3b_top_speed/rep3.mp4) | [png](holdout/T3b_top_speed/rep3_card.png) | [csv](holdout/T3b_top_speed/rep3.csv) | 10.81 | camera 2.4 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.6332 | 0.01266 | 3 | 0.6317 | 0.6431 | 0.6248 |
| dist | m | 0.4039 | 0.0152 | 3 | 0.3874 | 0.407 | 0.4173 |
| tau_v | s | 0.103 | 0.03536 | 3 | 0.138 | 0.06732 | 0.1037 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1283 | 0.05528 | 3 | 0.1922 | 0.09513 | 0.09771 |
| coast_dist | m | 0.01054 | 0.01029 | 3 | 0.02242 | 0.004699 | 0.004503 |
| v_ss_max * | m/s | 0.6332 | 0.01266 | 3 | 0.6317 | 0.6431 | 0.6248 |
| v_k1 | m/s | 0.2622 | 0.03865 | 3 | 0.2833 | 0.2856 | 0.2175 |
| v_k3 | m/s | -0.2974 | 0.01388 | 3 | -0.3096 | -0.2823 | -0.3002 |
| v_k5 | m/s | 0.4189 | 0.008377 | 3 | 0.4182 | 0.4216 | 0.4169 |
| v_k7 | m/s | -0.4257 | 0.02237 | 3 | -0.4493 | -0.4048 | -0.423 |
| v_k9 | m/s | 0.6331 | 0.01266 | 3 | 0.6317 | 0.643 | 0.6245 |
| v_k11 | m/s | -0.5795 | 0.02574 | 3 | -0.552 | -0.603 | -0.5834 |
| v_ss_s0 | m/s | 0.2622 | 0.03856 | 3 | 0.2833 | 0.2856 | 0.2177 |
| v_ss_s1 | m/s | 0.2975 | 0.01393 | 3 | 0.3097 | 0.2823 | 0.3003 |
| v_ss_s2 | m/s | 0.4189 | 0.008377 | 3 | 0.4182 | 0.4216 | 0.4169 |
| v_ss_s3 | m/s | 0.4258 | 0.02243 | 3 | 0.4494 | 0.4048 | 0.4231 |
| v_ss_s4 | m/s | 0.6332 | 0.01266 | 3 | 0.6317 | 0.6431 | 0.6248 |
| v_ss_s5 | m/s | 0.5796 | 0.02567 | 3 | 0.5523 | 0.6032 | 0.5834 |
| w_k1 | rad/s | 0.03523 | 0.03658 | 3 | 0.07329 | 0.03205 | 0.0003349 |
| w_k3 | rad/s | 0.03701 | 0.06201 | 3 | 0.08558 | -0.03284 | 0.05829 |
| w_k5 | rad/s | 0.01359 | 0.05558 | 3 | -0.01224 | -0.02437 | 0.07739 |
| w_k7 | rad/s | 0.07251 | 0.04902 | 3 | 0.1214 | 0.02334 | 0.07281 |
| w_k9 | rad/s | -0.008545 | 0.07737 | 3 | -0.09514 | 0.05379 | 0.01571 |
| w_k11 | rad/s | 0.001924 | 0.08334 | 3 | 0.03035 | 0.06733 | -0.09191 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T4_arc  (3/3 repeats)

![T4_arc paths](holdout/T4_arc/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T4_arc/rep1_annotated.mp4) | [mp4](holdout/T4_arc/rep1.mp4) | [png](holdout/T4_arc/rep1_card.png) | [csv](holdout/T4_arc/rep1.csv) | 11.4 | camera 1.8 cm |
| 2 | [mp4](holdout/T4_arc/rep2_annotated.mp4) | [mp4](holdout/T4_arc/rep2.mp4) | [png](holdout/T4_arc/rep2_card.png) | [csv](holdout/T4_arc/rep2.csv) | 11.2 | camera 2.4 cm |
| 3 | [mp4](holdout/T4_arc/rep3_annotated.mp4) | [mp4](holdout/T4_arc/rep3.mp4) | [png](holdout/T4_arc/rep3_card.png) | [csv](holdout/T4_arc/rep3.csv) | 10.77 | camera 2.2 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.07294 | 0.01681 | 3 | 0.0923 | 0.06201 | 0.06452 |
| coast_dist | m | 0.003452 | 0.001 | 3 | 0.003243 | 0.00292 | 0.004192 |
| arc_radius | m | 0.6074 | 0.04821 | 3 | 0.5867 | 0.573 | 0.6625 |
| v_k1 | m/s | 0.1118 | 0.01035 | 3 | 0.1002 | 0.1201 | 0.1151 |
| w_k1 | rad/s | 0.2111 | 0.02 | 3 | 0.22 | 0.2088 | 0.2044 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T5_stop  (3/3 repeats)

![T5_stop paths](holdout/T5_stop/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T5_stop/rep1_annotated.mp4) | [mp4](holdout/T5_stop/rep1.mp4) | [png](holdout/T5_stop/rep1_card.png) | [csv](holdout/T5_stop/rep1.csv) | 11.4 | camera 3.3 cm |
| 2 | [mp4](holdout/T5_stop/rep2_annotated.mp4) | [mp4](holdout/T5_stop/rep2.mp4) | [png](holdout/T5_stop/rep2_card.png) | [csv](holdout/T5_stop/rep2.csv) | 10.98 | camera 1.1 cm |
| 3 | [mp4](holdout/T5_stop/rep3_annotated.mp4) | [mp4](holdout/T5_stop/rep3.mp4) | [png](holdout/T5_stop/rep3_card.png) | [csv](holdout/T5_stop/rep3.csv) | 10.92 | camera 3.1 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.1938 | 0.01106 | 3 | 0.1812 | 0.198 | 0.2021 |
| dist | m | 0.5573 | 0.01172 | 3 | 0.5568 | 0.5458 | 0.5692 |
| tau_v | s | 0.2174 | 0.06457 | 3 | 0.211 | 0.285 | 0.1563 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time * | s | 0.1228 | 0.01668 | 3 | 0.1369 | 0.1044 | 0.1272 |
| coast_dist * | m | 0.006533 | 0.001 | 3 | 0.00737 | 0.006398 | 0.005832 |
| v_ss_max | m/s | 0.1938 | 0.01106 | 3 | 0.1812 | 0.198 | 0.2021 |
| v_k1 | m/s | 0.1936 | 0.01107 | 3 | 0.1811 | 0.1979 | 0.202 |
| v_ss_s0 | m/s | 0.1938 | 0.01106 | 3 | 0.1812 | 0.198 | 0.2021 |
| w_k1 | rad/s | -0.0034 | 0.04535 | 3 | 0.04178 | -0.04893 | -0.003049 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### T6_spin_sweep  (3/3 repeats)

![T6_spin_sweep paths](holdout/T6_spin_sweep/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/T6_spin_sweep/rep1_annotated.mp4) | [mp4](holdout/T6_spin_sweep/rep1.mp4) | [png](holdout/T6_spin_sweep/rep1_card.png) | [csv](holdout/T6_spin_sweep/rep1.csv) | 11.06 | camera 2.4 cm |
| 2 | [mp4](holdout/T6_spin_sweep/rep2_annotated.mp4) | [mp4](holdout/T6_spin_sweep/rep2.mp4) | [png](holdout/T6_spin_sweep/rep2_card.png) | [csv](holdout/T6_spin_sweep/rep2.csv) | 11.16 | camera 2.5 cm |
| 3 | [mp4](holdout/T6_spin_sweep/rep3_annotated.mp4) | [mp4](holdout/T6_spin_sweep/rep3.mp4) | [png](holdout/T6_spin_sweep/rep3_card.png) | [csv](holdout/T6_spin_sweep/rep3.csv) | 10.58 | camera 1.7 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0.4419 | 0.5331 | 3 | 1.034 | 0.2917 | 0 |
| omega_mean | rad/s | 0.09863 | 0.09351 | 3 | 0.04437 | 0.04491 | 0.2066 |
| omega_ss | rad/s | 0.14 | 0.04826 | 3 | 0.0897 | 0.1442 | 0.1859 |
| dyaw | rad | 0.1973 | 0.187 | 3 | 0.08875 | 0.08983 | 0.4132 |
| tau_omega | s | 0.08892 | 0.1523 | 3 | 0.001 | 0.2648 | 0.001 |
| turn_walk | m | 0.007879 | 0.001327 | 3 | 0.00637 | 0.008403 | 0.008864 |
| omega_max | rad/s | 0.7054 | 0.04046 | 3 | 0.7386 | 0.7173 | 0.6604 |
| spin_coast_time | s | 0.07125 | 0.03139 | 3 | 0.1052 | 0.06536 | 0.04323 |
| spin_coast_angle | rad | 0.0124 | 0.0016 | 3 | 0.01314 | 0.01056 | 0.01349 |
| omega_s0 * | rad/s | 0.1515 | 0.06529 | 3 | 0.1066 | 0.1215 | 0.2264 |
| omega_s1 * | rad/s | 0.4129 | 0.1079 | 3 | 0.4945 | 0.2905 | 0.4535 |
| omega_s2 * | rad/s | 0.484 | 0.08966 | 3 | 0.4743 | 0.3996 | 0.5781 |
| omega_s3 * | rad/s | 0.7054 | 0.04046 | 3 | 0.7386 | 0.7173 | 0.6604 |
| v_k1 | m/s | -0.001176 | 0.005 | 3 | -0.006389 | -0.0006196 | 0.00348 |
| v_k2 | m/s | -0.007171 | 0.005 | 3 | -0.002053 | -0.01177 | -0.007683 |
| v_k3 | m/s | -0.01175 | 0.02742 | 3 | -0.0427 | -0.002017 | 0.009477 |
| v_k4 | m/s | -0.01448 | 0.01086 | 3 | -0.02703 | -0.008175 | -0.008249 |
| w_k1 | rad/s | 0.1515 | 0.06529 | 3 | 0.1066 | 0.1215 | 0.2264 |
| w_k2 | rad/s | 0.4129 | 0.1079 | 3 | 0.4945 | 0.2905 | 0.4535 |
| w_k3 | rad/s | 0.484 | 0.08966 | 3 | 0.4743 | 0.3996 | 0.5781 |
| w_k4 | rad/s | 0.7054 | 0.04046 | 3 | 0.7386 | 0.7173 | 0.6604 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R1_straight_fb  (3/3 repeats)

![R1_straight_fb paths](holdout/R1_straight_fb/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/R1_straight_fb/rep1_annotated.mp4) | [mp4](holdout/R1_straight_fb/rep1.mp4) | [png](holdout/R1_straight_fb/rep1_card.png) | [csv](holdout/R1_straight_fb/rep1.csv) | 11.35 | camera 1.4 cm |
| 2 | [mp4](holdout/R1_straight_fb/rep2_annotated.mp4) | [mp4](holdout/R1_straight_fb/rep2.mp4) | [png](holdout/R1_straight_fb/rep2_card.png) | [csv](holdout/R1_straight_fb/rep2.csv) | 10.89 | camera 1.0 cm |
| 3 | [mp4](holdout/R1_straight_fb/rep3_annotated.mp4) | [mp4](holdout/R1_straight_fb/rep3.mp4) | [png](holdout/R1_straight_fb/rep3_card.png) | [csv](holdout/R1_straight_fb/rep3.csv) | 10.88 | camera 2.1 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.09387 | 0.005644 | 3 | 0.09965 | 0.09357 | 0.08838 |
| dist | m | 0.2186 | 0.02113 | 3 | 0.2135 | 0.2419 | 0.2006 |
| tau_v | s | 0.1221 | 0.04849 | 3 | 0.09831 | 0.1779 | 0.09007 |
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.02644 | 0.02345 | 3 | 0.04471 | 0 | 0.03461 |
| coast_dist | m | 0.0004809 | 0.001 | 3 | 0.001192 | 0 | 0.0002506 |
| v_ss_max | m/s | 0.2699 | 0.01427 | 3 | 0.2782 | 0.278 | 0.2534 |
| v_k1 * | m/s | 0.09309 | 0.006065 | 3 | 0.0996 | 0.09205 | 0.08761 |
| v_k3 * | m/s | -0.08834 | 0.01205 | 3 | -0.07461 | -0.09325 | -0.09717 |
| v_k5 * | m/s | 0.187 | 0.01207 | 3 | 0.2009 | 0.1798 | 0.1802 |
| v_k7 * | m/s | -0.1998 | 0.01493 | 3 | -0.202 | -0.1839 | -0.2135 |
| v_k9 * | m/s | 0.2538 | 0.02373 | 3 | 0.2782 | 0.2523 | 0.2308 |
| v_k11 * | m/s | -0.2664 | 0.01237 | 3 | -0.2678 | -0.278 | -0.2534 |
| v_ss_s0 | m/s | 0.09387 | 0.005644 | 3 | 0.09965 | 0.09357 | 0.08838 |
| v_ss_s1 | m/s | 0.0887 | 0.0121 | 3 | 0.07492 | 0.09363 | 0.09755 |
| v_ss_s2 | m/s | 0.1873 | 0.01183 | 3 | 0.2009 | 0.1804 | 0.1805 |
| v_ss_s3 | m/s | 0.2002 | 0.01541 | 3 | 0.2021 | 0.184 | 0.2146 |
| v_ss_s4 | m/s | 0.2539 | 0.02371 | 3 | 0.2782 | 0.2526 | 0.2309 |
| v_ss_s5 | m/s | 0.2665 | 0.01236 | 3 | 0.268 | 0.278 | 0.2534 |
| w_k1 * | rad/s | -1.441e-05 | 0.02341 | 3 | 0.02395 | -0.02283 | -0.001154 |
| w_k3 * | rad/s | 0.02673 | 0.05015 | 3 | 0.08358 | -0.01124 | 0.007846 |
| w_k5 * | rad/s | -0.01009 | 0.03469 | 3 | -0.04435 | 0.02501 | -0.01092 |
| w_k7 * | rad/s | 0.006345 | 0.029 | 3 | -0.02362 | 0.008395 | 0.03426 |
| w_k9 * | rad/s | -0.01437 | 0.02 | 3 | 0.004442 | -0.03366 | -0.0139 |
| w_k11 * | rad/s | -0.00718 | 0.06777 | 3 | 0.06453 | -0.07016 | -0.01591 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R2_spin_rates  (3/3 repeats)

![R2_spin_rates paths](holdout/R2_spin_rates/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/R2_spin_rates/rep1_annotated.mp4) | [mp4](holdout/R2_spin_rates/rep1.mp4) | [png](holdout/R2_spin_rates/rep1_card.png) | [csv](holdout/R2_spin_rates/rep1.csv) | 11.32 | camera 1.2 cm |
| 2 | [mp4](holdout/R2_spin_rates/rep2_annotated.mp4) | [mp4](holdout/R2_spin_rates/rep2.mp4) | [png](holdout/R2_spin_rates/rep2_card.png) | [csv](holdout/R2_spin_rates/rep2.csv) | 11.1 | camera 3.5 cm |
| 3 | [mp4](holdout/R2_spin_rates/rep3_annotated.mp4) | [mp4](holdout/R2_spin_rates/rep3.mp4) | [png](holdout/R2_spin_rates/rep3_card.png) | [csv](holdout/R2_spin_rates/rep3.csv) | 10.61 | camera 1.3 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0.9283 | 0.5532 | 3 | 0.3716 | 1.478 | 0.9353 |
| omega_mean | rad/s | 0.09388 | 0.0236 | 3 | 0.06664 | 0.1081 | 0.1069 |
| omega_ss | rad/s | 0.1592 | 0.06077 | 3 | 0.08954 | 0.1864 | 0.2015 |
| dyaw | rad | 0.2816 | 0.07079 | 3 | 0.1999 | 0.3244 | 0.3206 |
| tau_omega | s | 0.8231 | 0.7083 | 3 | 0.06994 | 1.476 | 0.9234 |
| turn_walk | m | 0.008183 | 0.003253 | 3 | 0.006405 | 0.01194 | 0.006206 |
| omega_max | rad/s | 0.5103 | 0.07588 | 3 | 0.597 | 0.4562 | 0.4776 |
| spin_coast_time | s | 0.006447 | 0.01117 | 3 | 0 | 0.01934 | 0 |
| spin_coast_angle | rad | 0.00015 | 0.001 | 3 | 0 | 0.00045 | 0 |
| omega_s0 | rad/s | 0.1727 | 0.06948 | 3 | 0.09467 | 0.1955 | 0.2279 |
| omega_s1 | rad/s | 0.1543 | 0.03777 | 3 | 0.1233 | 0.1964 | 0.1433 |
| omega_s2 | rad/s | 0.1963 | 0.05916 | 3 | 0.1415 | 0.1884 | 0.259 |
| omega_s3 | rad/s | 0.2299 | 0.04812 | 3 | 0.1976 | 0.207 | 0.2852 |
| omega_s4 | rad/s | 0.3642 | 0.09761 | 3 | 0.4274 | 0.4134 | 0.2518 |
| omega_s5 | rad/s | 0.3926 | 0.07167 | 3 | 0.4067 | 0.4562 | 0.315 |
| omega_s6 | rad/s | 0.4367 | 0.03583 | 3 | 0.4214 | 0.411 | 0.4776 |
| omega_s7 | rad/s | 0.4853 | 0.1057 | 3 | 0.597 | 0.387 | 0.472 |
| v_k1 | m/s | -0.008357 | 0.005944 | 3 | -0.007215 | -0.01479 | -0.003066 |
| v_k3 | m/s | -0.001961 | 0.005 | 3 | 0.001633 | -0.006111 | -0.001406 |
| v_k5 | m/s | -0.001956 | 0.005 | 3 | -0.004749 | -0.003951 | 0.002833 |
| v_k7 | m/s | 0.003189 | 0.009442 | 3 | 0.00619 | 0.01077 | -0.007389 |
| v_k9 | m/s | -0.000915 | 0.005 | 3 | -0.001052 | -0.00304 | 0.001347 |
| v_k11 | m/s | -0.01452 | 0.01338 | 3 | -0.003758 | -0.02951 | -0.01031 |
| v_k13 | m/s | 0.01921 | 0.02286 | 3 | 0.04108 | -0.004526 | 0.02107 |
| v_k15 | m/s | -0.007065 | 0.00722 | 3 | -0.002557 | -0.01539 | -0.003245 |
| w_k1 * | rad/s | 0.1727 | 0.06948 | 3 | 0.09467 | 0.1955 | 0.2279 |
| w_k3 * | rad/s | -0.1543 | 0.03777 | 3 | -0.1233 | -0.1964 | -0.1433 |
| w_k5 * | rad/s | 0.1963 | 0.05916 | 3 | 0.1415 | 0.1884 | 0.259 |
| w_k7 * | rad/s | -0.2299 | 0.04812 | 3 | -0.1976 | -0.207 | -0.2852 |
| w_k9 * | rad/s | 0.3642 | 0.09761 | 3 | 0.4274 | 0.4134 | 0.2518 |
| w_k11 * | rad/s | -0.3926 | 0.07167 | 3 | -0.4067 | -0.4562 | -0.315 |
| w_k13 * | rad/s | 0.4367 | 0.03583 | 3 | 0.4214 | 0.411 | 0.4776 |
| w_k15 * | rad/s | -0.4853 | 0.1057 | 3 | -0.597 | -0.387 | -0.472 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R3_arcs_slow  (3/3 repeats)

![R3_arcs_slow paths](holdout/R3_arcs_slow/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/R3_arcs_slow/rep1_annotated.mp4) | [mp4](holdout/R3_arcs_slow/rep1.mp4) | [png](holdout/R3_arcs_slow/rep1_card.png) | [csv](holdout/R3_arcs_slow/rep1.csv) | 11.09 | camera 1.8 cm |
| 2 | [mp4](holdout/R3_arcs_slow/rep2_annotated.mp4) | [mp4](holdout/R3_arcs_slow/rep2.mp4) | [png](holdout/R3_arcs_slow/rep2_card.png) | [csv](holdout/R3_arcs_slow/rep2.csv) | 11.07 | camera 1.0 cm |
| 3 | [mp4](holdout/R3_arcs_slow/rep3_annotated.mp4) | [mp4](holdout/R3_arcs_slow/rep3.mp4) | [png](holdout/R3_arcs_slow/rep3_card.png) | [csv](holdout/R3_arcs_slow/rep3.csv) | 10.71 | camera 2.8 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.08027 | 0.03822 | 3 | 0.03647 | 0.1068 | 0.09752 |
| coast_dist | m | 0.003806 | 0.002156 | 3 | 0.001352 | 0.00467 | 0.005396 |
| arc_radius | m | 1.427 | 0.2604 | 3 | 1.669 | 1.461 | 1.151 |
| v_k1 * | m/s | 0.1115 | 0.007335 | 3 | 0.1042 | 0.1112 | 0.1189 |
| v_k3 * | m/s | -0.1097 | 0.009093 | 3 | -0.1077 | -0.1018 | -0.1196 |
| v_k5 * | m/s | 0.1022 | 0.01652 | 3 | 0.08458 | 0.1174 | 0.1045 |
| v_k7 * | m/s | -0.114 | 0.01361 | 3 | -0.1074 | -0.1049 | -0.1296 |
| v_k9 * | m/s | 0.1238 | 0.00557 | 3 | 0.1176 | 0.1255 | 0.1284 |
| v_k11 * | m/s | -0.1101 | 0.005 | 3 | -0.1054 | -0.1141 | -0.1107 |
| v_k13 * | m/s | 0.117 | 0.005 | 3 | 0.1141 | 0.1142 | 0.1227 |
| v_k15 * | m/s | -0.1071 | 0.01601 | 3 | -0.1135 | -0.08892 | -0.119 |
| v_k17 * | m/s | 0.1184 | 0.01464 | 3 | 0.1112 | 0.1088 | 0.1353 |
| v_k19 * | m/s | -0.1142 | 0.005 | 3 | -0.1115 | -0.1145 | -0.1166 |
| v_k21 * | m/s | 0.1076 | 0.01141 | 3 | 0.09732 | 0.1199 | 0.1057 |
| v_k23 * | m/s | -0.1259 | 0.01675 | 3 | -0.1093 | -0.1428 | -0.1256 |
| w_k1 * | rad/s | 0.06134 | 0.06678 | 3 | 0.03293 | 0.1376 | 0.01347 |
| w_k3 * | rad/s | -0.07537 | 0.08015 | 3 | -0.162 | -0.06038 | -0.003764 |
| w_k5 * | rad/s | 0.04667 | 0.02796 | 3 | 0.07864 | 0.03458 | 0.02679 |
| w_k7 * | rad/s | -0.1306 | 0.06743 | 3 | -0.2032 | -0.1187 | -0.06989 |
| w_k9 * | rad/s | 0.194 | 0.05065 | 3 | 0.1418 | 0.2429 | 0.1973 |
| w_k11 * | rad/s | -0.1768 | 0.09112 | 3 | -0.2671 | -0.1785 | -0.08488 |
| w_k13 * | rad/s | -0.0348 | 0.05124 | 3 | -0.03892 | 0.01838 | -0.08385 |
| w_k15 * | rad/s | 0.05481 | 0.04154 | 3 | 0.007098 | 0.07448 | 0.08286 |
| w_k17 * | rad/s | -0.1308 | 0.0216 | 3 | -0.1073 | -0.1353 | -0.1499 |
| w_k19 * | rad/s | 0.07846 | 0.02 | 3 | 0.0778 | 0.0646 | 0.09297 |
| w_k21 * | rad/s | -0.281 | 0.09521 | 3 | -0.3907 | -0.2202 | -0.2321 |
| w_k23 * | rad/s | 0.1181 | 0.09528 | 3 | 0.2092 | 0.126 | 0.01911 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R4_arcs_fast  (3/3 repeats)

![R4_arcs_fast paths](holdout/R4_arcs_fast/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/R4_arcs_fast/rep1_annotated.mp4) | [mp4](holdout/R4_arcs_fast/rep1.mp4) | [png](holdout/R4_arcs_fast/rep1_card.png) | [csv](holdout/R4_arcs_fast/rep1.csv) | 11.04 | camera 0.6 cm |
| 2 | [mp4](holdout/R4_arcs_fast/rep2_annotated.mp4) | [mp4](holdout/R4_arcs_fast/rep2.mp4) | [png](holdout/R4_arcs_fast/rep2_card.png) | [csv](holdout/R4_arcs_fast/rep2.csv) | 11.06 | camera 3.3 cm |
| 3 | [mp4](holdout/R4_arcs_fast/rep3_annotated.mp4) | [mp4](holdout/R4_arcs_fast/rep3.mp4) | [png](holdout/R4_arcs_fast/rep3_card.png) | [csv](holdout/R4_arcs_fast/rep3.csv) | 10.81 | camera 2.6 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| t_lat | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| coast_time | s | 0.1174 | 0.0211 | 3 | 0.09457 | 0.1362 | 0.1213 |
| coast_dist | m | 0.01187 | 0.002811 | 3 | 0.01007 | 0.01043 | 0.01511 |
| arc_radius | m | 3.391 | 0.4261 | 3 | 3.056 | 3.871 | 3.246 |
| v_k1 * | m/s | 0.2488 | 0.02629 | 3 | 0.2725 | 0.2205 | 0.2534 |
| v_k3 * | m/s | -0.2592 | 0.03278 | 3 | -0.2217 | -0.2823 | -0.2737 |
| v_k5 * | m/s | 0.1803 | 0.005 | 3 | 0.1797 | 0.1793 | 0.1819 |
| v_k7 * | m/s | -0.1824 | 0.0071 | 3 | -0.1788 | -0.1906 | -0.1779 |
| v_k9 * | m/s | 0.1595 | 0.01932 | 3 | 0.1692 | 0.1721 | 0.1373 |
| v_k11 * | m/s | -0.1947 | 0.005 | 3 | -0.1897 | -0.1986 | -0.1957 |
| v_k13 * | m/s | 0.2359 | 0.005 | 3 | 0.2395 | 0.2308 | 0.2373 |
| v_k15 * | m/s | -0.2422 | 0.02803 | 3 | -0.2172 | -0.2369 | -0.2725 |
| v_k17 * | m/s | 0.1937 | 0.005 | 3 | 0.1949 | 0.1893 | 0.1969 |
| v_k19 * | m/s | -0.1864 | 0.006093 | 3 | -0.193 | -0.1809 | -0.1853 |
| v_k21 * | m/s | 0.1906 | 0.01182 | 3 | 0.2042 | 0.1827 | 0.1848 |
| v_k23 * | m/s | -0.1969 | 0.01388 | 3 | -0.1968 | -0.2108 | -0.183 |
| w_k1 * | rad/s | 0.03971 | 0.0212 | 3 | 0.01791 | 0.06026 | 0.04096 |
| w_k3 * | rad/s | -0.04367 | 0.0411 | 3 | -0.02376 | -0.09094 | -0.01631 |
| w_k5 * | rad/s | 0.09269 | 0.02308 | 3 | 0.06638 | 0.1021 | 0.1096 |
| w_k7 * | rad/s | -0.07926 | 0.09669 | 3 | -0.004061 | -0.1883 | -0.0454 |
| w_k9 * | rad/s | 0.2211 | 0.1046 | 3 | 0.1793 | 0.3401 | 0.1439 |
| w_k11 * | rad/s | -0.1646 | 0.03776 | 3 | -0.1665 | -0.1259 | -0.2014 |
| w_k13 * | rad/s | -0.04395 | 0.05357 | 3 | -0.1042 | -0.02586 | -0.001765 |
| w_k15 * | rad/s | 0.09343 | 0.08917 | 3 | 0.05266 | 0.03194 | 0.1957 |
| w_k17 * | rad/s | -0.09673 | 0.02 | 3 | -0.1064 | -0.07878 | -0.105 |
| w_k19 * | rad/s | 0.06643 | 0.05396 | 3 | 0.0482 | 0.02395 | 0.1272 |
| w_k21 * | rad/s | -0.2053 | 0.06585 | 3 | -0.2698 | -0.1382 | -0.2078 |
| w_k23 * | rad/s | 0.1604 | 0.03729 | 3 | 0.1668 | 0.1204 | 0.1941 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

### R5_nav_pattern  (3/3 repeats)

![R5_nav_pattern paths](holdout/R5_nav_pattern/paths.png)

| rep | annotated video | raw video | card | track | battery V | start gate |
|---|---|---|---|---|---|---|
| 1 | [mp4](holdout/R5_nav_pattern/rep1_annotated.mp4) | [mp4](holdout/R5_nav_pattern/rep1.mp4) | [png](holdout/R5_nav_pattern/rep1_card.png) | [csv](holdout/R5_nav_pattern/rep1.csv) | 10.96 | camera 2.0 cm |
| 2 | [mp4](holdout/R5_nav_pattern/rep2_annotated.mp4) | [mp4](holdout/R5_nav_pattern/rep2.mp4) | [png](holdout/R5_nav_pattern/rep2_card.png) | [csv](holdout/R5_nav_pattern/rep2.csv) | 10.85 | camera 1.3 cm |
| 3 | [mp4](holdout/R5_nav_pattern/rep3_annotated.mp4) | [mp4](holdout/R5_nav_pattern/rep3.mp4) | [png](holdout/R5_nav_pattern/rep3_card.png) | [csv](holdout/R5_nav_pattern/rep3.csv) | 10.8 | camera 1.8 cm |

| feature | unit | mean | sigma | n | rep 1 | rep 2 | rep 3 |
|---|---|---|---|---|---|---|---|
| v_ss | m/s | 0.2387 | 0.0129 | 3 | 0.2239 | 0.2452 | 0.2471 |
| dist | m | 0.2277 | 0.007208 | 3 | 0.226 | 0.2214 | 0.2356 |
| t_lat | s | 0.04739 | 0.05846 | 3 | 0.1127 | 0 | 0.02946 |
| coast_time | s | 0.1219 | 0.08436 | 3 | 0.1256 | 0.0358 | 0.2044 |
| coast_dist | m | 0.006271 | 0.00547 | 3 | 0.007135 | 0.0004201 | 0.01126 |
| v_ss_max | m/s | 0.257 | 0.01096 | 3 | 0.2551 | 0.2687 | 0.2471 |
| omega_mean | rad/s | 0.2543 | 0.04478 | 3 | 0.2122 | 0.2492 | 0.3013 |
| omega_ss | rad/s | 0.4474 | 0.1155 | 3 | 0.3545 | 0.4109 | 0.5767 |
| dyaw | rad | 0.3051 | 0.05374 | 3 | 0.2546 | 0.2991 | 0.3616 |
| tau_omega | s | 0.4494 | 0.1364 | 3 | 0.5355 | 0.2922 | 0.5205 |
| turn_walk | m | 0.01792 | 0.01589 | 3 | 0.01068 | 0.03614 | 0.00694 |
| omega_max | rad/s | 0.4722 | 0.09199 | 3 | 0.4095 | 0.4292 | 0.5778 |
| spin_coast_time | s | 0 | 0.001 | 3 | 0 | 0 | 0 |
| spin_coast_angle | rad | 0 | 0.001 | 3 | 0 | 0 | 0 |
| arc_radius | m | 1.292 | 0.7931 | 3 | 2.132 | 1.188 | 0.5559 |
| omega_s0 | rad/s | 0.4403 | 0.125 | 3 | 0.4095 | 0.3335 | 0.5778 |
| omega_s1 | rad/s | 0.3961 | 0.03091 | 3 | 0.368 | 0.4292 | 0.3912 |
| v_k1 * | m/s | 0.005753 | 0.008488 | 3 | -0.004041 | 0.01031 | 0.01099 |
| v_k2 * | m/s | 0.1928 | 0.01143 | 3 | 0.1931 | 0.204 | 0.1812 |
| v_k3 * | m/s | 0.2375 | 0.01235 | 3 | 0.2234 | 0.2424 | 0.2466 |
| v_k4 * | m/s | 0.1312 | 0.0256 | 3 | 0.1474 | 0.1017 | 0.1444 |
| v_k6 * | m/s | -0.1458 | 0.009795 | 3 | -0.1473 | -0.1353 | -0.1547 |
| v_k7 * | m/s | -0.2568 | 0.01116 | 3 | -0.2551 | -0.2687 | -0.2466 |
| v_k8 * | m/s | -0.1969 | 0.01271 | 3 | -0.2082 | -0.1995 | -0.1831 |
| v_k9 * | m/s | -0.004176 | 0.005 | 3 | -0.00355 | -0.008825 | -0.0001539 |
| v_ss_s0 | m/s | 0.2387 | 0.0129 | 3 | 0.2239 | 0.2452 | 0.2471 |
| v_ss_s1 | m/s | 0.2568 | 0.01117 | 3 | 0.2551 | 0.2687 | 0.2466 |
| w_k1 * | rad/s | 0.4403 | 0.125 | 3 | 0.4095 | 0.3335 | 0.5778 |
| w_k2 * | rad/s | 0.1104 | 0.05734 | 3 | 0.099 | 0.05959 | 0.1726 |
| w_k3 * | rad/s | 0.006894 | 0.0255 | 3 | -0.01817 | 0.006051 | 0.0328 |
| w_k4 * | rad/s | -0.2114 | 0.05576 | 3 | -0.1596 | -0.2704 | -0.2043 |
| w_k6 * | rad/s | 0.1098 | 0.0382 | 3 | 0.1527 | 0.07954 | 0.09706 |
| w_k7 * | rad/s | 0.06555 | 0.03258 | 3 | 0.07901 | 0.02839 | 0.08924 |
| w_k8 * | rad/s | -0.103 | 0.05189 | 3 | -0.05501 | -0.158 | -0.09583 |
| w_k9 * | rad/s | -0.3961 | 0.03091 | 3 | -0.368 | -0.4292 | -0.3912 |

\* = scored by the offline fit (loop_config.yaml `scoring`).

