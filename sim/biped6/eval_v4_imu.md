Walking (10 s episodes, command 15 cm/s, so 150 cm is the target):

| version | C044 / C046 at | nominal: forward / fell | randomized: forward mean (min) | sideways | falls |
|---|---|---|---|---:|---:|
| v4_lock | pitch / yaw | +138 cm / no | 259 cm (71) | 77 cm | 2/20 |

Load while walking (all randomized episodes):

| version | joint | servo | torque mean | torque p95 | duty p95 | duty max |
|---|---|---|---:|---:|---:|---:|
| v4_lock | **yaw** | C046 5 V | 0.03 Nm | 0.10 Nm | **0.07** | 0.18 |
| v4_lock | roll | 12 V | 0.96 Nm | 2.17 Nm | 0.97 | 0.97 |
| v4_lock | **pitch** | C044 5 V | 0.56 Nm | 1.13 Nm | **0.97** | 0.97 |
| v4_lock | knee | 12 V | 1.13 Nm | 2.50 Nm | 0.97 | 0.97 |
| v4_lock | ankle | 12 V | 0.99 Nm | 2.55 Nm | 0.86 | 0.97 |
