# Experimental Parameter Estimate

## Run Metadata

- bag: `rosbags/gps_slip_20260510_162737`
- mode: `odom_cov`
- scenario: `slip`
- duration_sec: `88.2004`
- total_odom_samples: `981`
- used_drive_samples: `303`
- drive_source: `odom`
- cmd_vel_interpolation: `zero_order_hold`
- missing_topics: `none`

## Key Statistics

| signal | count | median | p10 | p90 | p95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| current_std | 303 | 9.48921 | 7.18263 | 12.8312 | 16.6209 |
| traction_efficiency | 303 | 0.370223 | 0.28448 | 0.445957 | 0.47655 |
| slip_ratio | 303 | 0.629777 | 0.554043 | 0.71552 | 0.74357 |
| speed_residual_sq | 303 | 0.017677 | 0.0137 | 0.022637 | 0.024808 |
| probe_angle_deg | 303 | 221.069 | 220.97 | 222.292 | 222.33 |
| slip_cov_scale_candidates | 303 | 0.028047 | 0.024692 | 0.031823 | 0.033221 |

## Recommendations

- normal_current_std: `16.6209`
- normal_traction_efficiency_p10: `0.28448`
- slip_cov_scale_candidate: `0.031823`

## Notes

- Treat these values as candidates, not final controller constants.
- Estimate hard/soft/contact probe angles from separate labeled bags.
- Compare repeated runs before changing robot control parameters.
