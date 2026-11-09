params (tuned_params.json): `{"kp_pitch": 1.40657, "kd_pitch": 0.05578, "kp_speed": 0.01834, "ki_speed": 0.00139, "comp_alpha": 0.99382, "kp_yaw": 0.18911, "max_speed_mm_s": 900}`

| scenario                     | pass | metrics |
|------------------------------|------|---------|
| stand 30 s                   | PASS | alive 30.5s, pitch std 0.02°, mean -0.06°, drift 0.04m, est err 0.02° |
| push 2 N 0.2 s               | PASS | max dev 7.4°, settle 1.41s, disp 0.13m |
| track 0.3 m/s                | PASS | v 0.306 m/s, ripple 0.001, rise 0.46s, stop 1.19s |
| turn 1 rad/s                 | PASS | pitch std 0.03°, yaw 0.92 rad/s |
| phone 134 g stand 30 s       | PASS | alive 30.5s, pitch std 0.02°, mean 0.06°, drift 0.03m, est err 0.02° |
| phone 134 g push 2 N         | PASS | max dev 7.4°, settle 1.41s, disp 0.11m |
| phone 134 g track 0.3        | PASS | v 0.303 m/s, ripple 0.001, rise 0.51s, stop 1.19s |
| phone 214 g stand 30 s       | PASS | alive 30.5s, pitch std 0.02°, mean -0.15°, drift 0.10m, est err 0.02° |
| phone 214 g push 2 N         | PASS | max dev 7.3°, settle 1.42s, disp 0.14m |
| phone 214 g track 0.3        | PASS | v 0.308 m/s, ripple 0.001, rise 0.45s, stop 1.19s |
| push 4 N 0.2 s (margin)      | PASS | max dev 8.2°, settle 2.42s, disp 0.29m |
