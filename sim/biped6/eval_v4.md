Walking (10 s episodes, command 15 cm/s, so 150 cm is the target):

| version | C044 / C046 at | nominal: forward / fell | randomized: forward mean (min) | sideways | falls |
|---|---|---|---|---:|---:|
| v3_pitch | pitch / - | +123 cm / no | 112 cm (17) | 35 cm | 1/20 |
| v4_lock | pitch / yaw | +195 cm / no | 155 cm (54) | 97 cm | 7/20 |
| v5_lock | pitch / yaw | -10 cm / no | 122 cm (-88) | 188 cm | 6/20 |

Load while walking (all randomized episodes):

| version | joint | servo | torque mean | torque p95 | duty p95 | duty max |
|---|---|---|---:|---:|---:|---:|
| v3_pitch | roll | 12 V | 0.90 Nm | 2.35 Nm | 0.97 | 0.97 |
| v3_pitch | **pitch** | C044 5 V | 0.29 Nm | 0.89 Nm | **0.97** | 0.97 |
| v3_pitch | knee | 12 V | 1.25 Nm | 3.12 Nm | 0.97 | 0.97 |
| v3_pitch | ankle | 12 V | 0.18 Nm | 0.46 Nm | 0.06 | 0.97 |
| v4_lock | **yaw** | C046 5 V | 0.04 Nm | 0.12 Nm | **0.08** | 0.16 |
| v4_lock | roll | 12 V | 1.02 Nm | 2.19 Nm | 0.97 | 0.97 |
| v4_lock | **pitch** | C044 5 V | 0.48 Nm | 1.11 Nm | **0.97** | 0.97 |
| v4_lock | knee | 12 V | 0.83 Nm | 2.12 Nm | 0.75 | 0.97 |
| v4_lock | ankle | 12 V | 0.93 Nm | 2.37 Nm | 0.85 | 0.97 |
| v5_lock | **yaw** | C046 5 V | 0.06 Nm | 0.20 Nm | **0.15** | 0.29 |
| v5_lock | roll | 12 V | 1.81 Nm | 3.40 Nm | 0.97 | 0.97 |
| v5_lock | **pitch** | C044 5 V | 0.86 Nm | 1.61 Nm | **0.97** | 0.97 |
| v5_lock | knee | 12 V | 1.08 Nm | 2.47 Nm | 0.78 | 0.97 |
| v5_lock | ankle | 12 V | 0.68 Nm | 2.23 Nm | 0.65 | 0.97 |
