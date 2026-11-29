# OVERNIGHT_REPORT (written by scripts/rl/s3_overnight.py)

| stage / step | run | result | decision |
|---|---|---|---|
| forward upright expert | data/rl/s3_dev_fwdupright3 | T_seg0 0.366, T_seg1 0.366 | pass |
| S3a student (distilled) | data/rl/s3a_student2 | {'forward': (0.41, 0.379), 'back': (0.572, 0.45)} | pass |
| S3b attempt 1 | data/rl/s3b_run0 | {'left': (0.224, 0.097), 'right': (0.158, 0.297), 'forward': (0.211, 0.229), 'back': (0.316, 0.109)} | retry / stop |
| S3b attempt 2 | data/rl/s3b_run1 | {'left': (0.234, 0.192), 'right': (0.01, 0.234), 'forward': (0.147, 0.199), 'back': (0.297, 0.142)} | retry / stop |
| chain | data/rl/s3b_run1 | S3b not passed | STOP (method review needed) |
