# OVERNIGHT_REPORT2

| step | run | result | decision |
|---|---|---|---|
| expert left try 1 | data/rl/s3x_left0 | T_seg0 0.777, T_seg1 0.649 | pass |
| expert right try 1 | data/rl/s3x_right0 | T_seg0 0.461, T_seg1 0.619 | pass |
| S3b student (distilled 4 experts) | data/rl/s3_student_s3b | {'forward': (0.435, 0.341), 'back': (0.548, 0.528), 'left': (0.476, 0.566), 'right': (0.435, 0.585)} | pass |
| expert turn_left try 1 | data/rl/s3x_turn_left0 | T_seg0 0.716, T_seg1 0.729 | pass |
| expert turn_right try 1 | data/rl/s3x_turn_right0 | T_seg0 0.756, T_seg1 0.762 | pass |
| S3c student (distilled 6 experts) | data/rl/s3_student_s3c | {'forward': (0.44, 0.379), 'back': (0.54, 0.56), 'left': (0.466, 0.514), 'right': (0.454, 0.551), 'turn_left': (0.577, 0.613), 'turn_right': (0.652, 0.672)} | pass |
| chain2 | data/rl/s3_student_s3c | S3b and S3c passed | DONE |
