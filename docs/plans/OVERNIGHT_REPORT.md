# OVERNIGHT_REPORT (written by scripts/rl/s3_overnight.py)

| stage / step | run | result | decision |
|---|---|---|---|
| forward upright expert | data/rl/s3_dev_fwdupright3 | T_seg0 0.366, T_seg1 0.366 | pass |
| S3a student (distilled) | data/rl/s3a_student2 | {'forward': (0.41, 0.379), 'back': (0.572, 0.45)} | pass |
