# Robot parameters calibration

Calibration of the odometry (wheel radii, wheel base), of the HTC Vive tracker mounting (lever arm, yaw offset) and of the gyro (scale, bias) against the HTC, from the bags of 15/12/2026: `giro_15_15` (straight), `giro_-15_15` (spin), `giro_0_15` (circle).

## Files

| File | What it is |
| --- | --- |
| `calibration_report.tex` / `.pdf` | Full report: data, models, assumptions, procedure, results, validation, limits |
| `calibration_overview.tex` / `.pdf` | One-page board: the "in short" of every step, how they depend on each other, values in use |
| `step1_board` … `step5_board` (`.tex` / `.pdf`) | One board per step: notation, data, messages, pre-processing, model, assumptions, regression, bootstrap, solution, where the value is used |
| `step4b_board.tex` / `.pdf` | Step 4b: mounting yaw from the circle (ICR), and its combination with step 4 |
| `calibration_output.txt` | Terminal output of `scripts/calibrate_odometry.py` (steps 1–5, CIs, dead-reckoning check) |
| `alpha_circle_output.txt` | Terminal output of `scripts/check_alpha_circle.py` (step 4b, combined α) |
| `figures/odometry_calibration*.png` | Figures of the report |
| `figures/step*_*.png` | Figures of the step boards |
| `figures/check_htracker_vs_raw.png` | Check: `Htracker` published by the robot = `Htracker_raw` − R·d₀ |

Scripts (in `../scripts/`): `calibrate_odometry.py` (steps 1–5), `check_alpha_circle.py` (step 4b). The `.tex` files compile with `pdflatex`.

## Results

95 % intervals from a moving-block bootstrap (B = 1000, blocks of 2 s).

| Parameter | Step | Nominal | Estimate | 95 % CI | Value in `mads.ini` |
| --- | --- | --- | --- | --- | --- |
| right wheel radius r_R | 1 + 2 | 0.088 m | 0.08838 m | [0.08663, 0.09034] | `[odometry_to_path_filter] wheel_radius_right = 0.08838` |
| left wheel radius r_L | 1 + 2 | 0.088 m | 0.08882 m | [0.08727, 0.09072] | `[odometry_to_path_filter] wheel_radius_left = 0.08882` |
| mean wheel radius | 1 + 2 | 0.088 m | 0.08860 m | [0.08693, 0.09047] | `[async_fusion]`, `[fuse_filter] wheel_radius = 0.0886` |
| wheel base b | 2 | 0.88 m | 0.8999 m | [0.8832, 0.9198] | `wheel_base = 0.8999` (`wheel_distance` in `[odometry_to_path_filter]`) |
| HTC lever arm d (tracker frame) | 3 | [0.670, 0.3174] m | [0.5285, 0.3960] m | d_x [0.5238, 0.5333], d_y [0.3910, 0.4016] | `htc.lever_arm` / `htc_lever_arm = [0.5285, 0.3960]` |
| HTC mounting yaw α, straight | 4 | 0° | 6.20° | [5.48, 7.22]° | – |
| HTC mounting yaw α, circle (ICR) | 4b | 0° | 7.11° | [6.27, 7.94]° | – |
| HTC mounting yaw α, combined | 4 + 4b | 0° | **6.68° ± 0.30° = 0.1166 rad** | ± 0.60° | `htc.yaw_offset` / `htc_yaw_offset = 0.1166` |
| gyro scale k | 5 | 1 | 1.0297 (giro_* session only) | [1.0257, 1.0335] | `imu.scale = 1.0` (nominal) |
| gyro bias β | 5 | 0 | −0.0424 rad/s (giro_* session only) | [−0.0435, −0.0411] | `imu.bias = 0.0`, `[fuse_filter] gyro_bias = 0.0` (nominal) |

Notes:

- The robot's own `Htracker` uses d₀ = [0.670, 0.3174] and no yaw offset: it is 16 cm off the wheel midpoint and its heading is 6.7° off. Our components read `Htracker_raw` and correct it; `fuse_filter` cannot (no keys).
- Gyro: in all the other bags the bias at standstill is between −0.0023 and +0.0006 rad/s, with changing sign, and the scale is about 1 (`rotazione_100`: 1.002). A fixed value cannot compensate it, so `mads.ini` keeps the nominal values; the 3rd-order attitude filter learns the residual bias from the HTC (step 5 board, box 10).
