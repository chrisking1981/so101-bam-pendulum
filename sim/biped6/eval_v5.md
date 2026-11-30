Walking (10 s episodes, command 15 cm/s, so 150 cm is the target):

| version | C044 / C046 at | nominal: forward / fell | randomized: forward mean (min) | sideways | falls |
|---|---|---|---|---:|---:|
| v3_pitch | pitch / - | +127 cm / no | 113 cm (3) | 35 cm | 0/20 |
| v5_lock | pitch / yaw | -1 cm / no | 138 cm (-91) | 157 cm | 4/20 |

Load while walking (all randomized episodes):

| version | joint | servo | torque mean | torque p95 | duty p95 | duty max |
|---|---|---|---:|---:|---:|---:|
| v3_pitch | roll | 12 V | 0.90 Nm | 2.34 Nm | 0.97 | 0.97 |
| v3_pitch | **pitch** | C044 5 V | 0.29 Nm | 0.90 Nm | **0.97** | 0.97 |
| v3_pitch | knee | 12 V | 1.25 Nm | 3.11 Nm | 0.97 | 0.97 |
| v3_pitch | ankle | 12 V | 0.18 Nm | 0.46 Nm | 0.06 | 0.97 |
| v5_lock | **yaw** | C046 5 V | 0.06 Nm | 0.20 Nm | **0.15** | 0.28 |
| v5_lock | roll | 12 V | 1.81 Nm | 3.40 Nm | 0.97 | 0.97 |
| v5_lock | **pitch** | C044 5 V | 0.86 Nm | 1.60 Nm | **0.97** | 0.97 |
| v5_lock | knee | 12 V | 1.09 Nm | 2.48 Nm | 0.79 | 0.97 |
| v5_lock | ankle | 12 V | 0.68 Nm | 2.22 Nm | 0.65 | 0.97 |
