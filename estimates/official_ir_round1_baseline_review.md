# Official IR Test Round 1 Baseline Review

## Scope

This report re-checks the two valid radius-split IR/EKF runs from `2026-05-10`.

Official round:

```text
Official IR Test Round 1
```

Included bags:

```text
rosbags/ir_ekf_radius_split_run1_20260510_220132
rosbags/ir_ekf_radius_split_run2_20260510_220442
```

Superseded pre-split and wrong-radius IR/EKF runs are intentionally excluded.

## Test Configuration

- Sensor layout: `0m`, `0.5m`, `1m`
- Main window: `0m -> 1m`
- Vehicle: temporary outdoor test vehicle with `6.5cm` wheel diameter
- Radius split:
  - `WHEEL_COMMAND_RADIUS = 0.08`
  - `WHEEL_ODOM_RADIUS = 0.0325`

## Main 0-1m Results

| trial | IR speed | cmd median | wheel odom median | wheel error | GPS velocity odom median | GPS velocity error | EKF median | EKF error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | `0.066068` | `0.193710` | `0.077938` | `+0.011870` | `0.045000` | `-0.021068` | `0.067497` | `+0.001429` |
| 2 | `0.075160` | `0.200612` | `0.080860` | `+0.005700` | `0.064500` | `-0.010660` | `0.077222` | `+0.002062` |

Ratios to IR speed:

| trial | cmd ratio | wheel ratio | GPS velocity odom ratio | EKF ratio |
| --- | ---: | ---: | ---: | ---: |
| 1 | `2.931995x` | `1.179670x` | `0.681120x` | `1.021635x` |
| 2 | `2.669143x` | `1.075842x` | `0.858173x` | `1.027439x` |

## Segment Results

| trial | segment | distance | elapsed | IR speed | wheel odom median | EKF median | GPS velocity odom median |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | `0-0.5m` | `0.5` | `6.510s` | `0.076805` | `0.077938` | `0.081043` | `0.052000` |
| 1 | `0.5-1m` | `0.5` | `8.626s` | `0.057964` | `0.077938` | `0.055166` | `0.039000` |
| 2 | `0-0.5m` | `0.5` | `6.159s` | `0.081182` | `0.080860` | `0.080828` | `0.063500` |
| 2 | `0.5-1m` | `0.5` | `7.146s` | `0.069969` | `0.080860` | `0.076728` | `0.065500` |

## Recorded Odom Covariance

`/odom.twist.covariance[0]` was already high in the original Round 1 bags.
The table separates moderate elevation from near-max covariance so future runs can be compared with the same thresholds.

| trial | scope | odom samples | median cov | mean cov | samples `> 0.2` | samples `> 10` | samples `>= 90` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | full bag | `802` | `0.015300` | `21.692549` | `213` | `211` | `138` |
| 1 | IR `0-1m` | `168` | `99.000000` | `82.305829` | `168` | `166` | `108` |
| 2 | full bag | `526` | `0.015300` | `27.874203` | `163` | `160` | `139` |
| 2 | IR `0-1m` | `148` | `99.000000` | `84.982220` | `142` | `139` | `118` |

Interpretation:

- EKF agreement with IR in Round 1 should not be read as proof that wheel odom was strongly fused.
- During the main IR windows, recorded wheel odom covariance was usually far above the current continuous-terrain cap target of `0.2`.
- The original bags therefore remain useful as a baseline for checking that the next run no longer leaves continuous-terrain covariance near `99.0`.

## Current-Code Mode Replay Estimate

The original bags do not contain `current_mode` log fields. The values below are a report-only replay estimate using `/present_current`, `/cmd_vel`, `/odom`, and the current `dyxel_sync.py` adaptive current-std logic. These mode labels were not recorded in the original bags.

| trial | scope | normal | learned_normal | continuous | shock |
| --- | --- | ---: | ---: | ---: | ---: |
| 1 | full bag current samples | `589` | `102` | `104` | `7` |
| 1 | IR `0-1m` current samples | `0` | `73` | `95` | `0` |
| 2 | full bag current samples | `363` | `43` | `113` | `7` |
| 2 | IR `0-1m` current samples | `6` | `39` | `100` | `3` |

Estimated current-only covariance under the current code:

| trial | IR `0-1m` samples | median current cov | mean current cov | max current cov | samples `>= 90` |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | `168` | `0.200000` | `0.119743` | `0.200000` | `0` |
| 2 | `148` | `0.200000` | `2.146544` | `99.000000` | `3` |

Estimated IR-window current std:

| trial | median avg current std | p90 | p95 | max | final baseline | final effective std |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | `10.561448` | `14.303898` | `15.868101` | `24.132536` | `10.026177` | `13.034030` |
| 2 | `11.299366` | `14.026733` | `14.678309` | `27.080931` | `10.023478` | `13.030522` |

Interpretation:

- With the current adaptive current-std logic, Round 1-like sustained rough sections would mostly classify as `continuous` or `learned_normal`, not as prolonged `shock`.
- Trial 2 still contains a small estimated `shock` section, which is consistent with preserving high covariance for brief impact-like events.
- This is not a substitute for a new live run because the original bags did not record `current_mode` directly.

## Next Comparison Target

For `Official IR Test Round 2`, compare against this baseline:

- IR speed should remain close to EKF speed.
- `/odom.twist.covariance[0]` should not remain near `99.0` during sustained continuous terrain.
- `current_mode=continuous` should appear for sustained rough terrain.
- `current_mode=shock` should be brief and reserved for impact-like sections.
- If EKF speed is pulled too far toward wheel odom, revisit `CONTINUOUS_TERRAIN_MAX_COV`.

## Verification

Executed:

```bash
ros2 bag info rosbags/ir_ekf_radius_split_run1_20260510_220132
ros2 bag info rosbags/ir_ekf_radius_split_run2_20260510_220442
python3 scripts/estimate_ir_speed_1m_start.py --bag rosbags/ir_ekf_radius_split_run1_20260510_220132 --output-md /tmp/round1_run1_ir.md --output-yaml /tmp/round1_run1_ir.yaml
python3 scripts/estimate_ir_speed_1m_start.py --bag rosbags/ir_ekf_radius_split_run2_20260510_220442 --output-md /tmp/round1_run2_ir.md --output-yaml /tmp/round1_run2_ir.yaml
source /opt/ros/humble/setup.bash && source install/setup.bash && python3 <report-only covariance/current-mode replay>
```

Results:

```text
Both bags have valid metadata and expected IR/GPS/odom/EKF topics.
IR analysis completed with status ok for both bags.
Recorded odom covariance and report-only current-mode replay were computed from the existing bags.
```
