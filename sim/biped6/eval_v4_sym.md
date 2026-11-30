Walking (10 s episodes, command 15 cm/s, so 150 cm is the target):

| version | C044 / C046 at | nominal: forward / fell | randomized: forward mean (min) | sideways | falls |
|---|---|---|---|---:|---:|
| v4_lock | pitch / yaw | +254 cm / no | 266 cm (176) | 77 cm | 0/20 |

Load while walking (all randomized episodes):

| version | joint | servo | torque mean | torque p95 | duty p95 | duty max |
|---|---|---|---:|---:|---:|---:|
| v4_lock | **yaw** | C046 5 V | 0.04 Nm | 0.16 Nm | **0.13** | 0.21 |
| v4_lock | roll | 12 V | 1.03 Nm | 2.37 Nm | 0.97 | 0.97 |
| v4_lock | **pitch** | C044 5 V | 0.44 Nm | 1.03 Nm | **0.97** | 0.97 |
| v4_lock | knee | 12 V | 0.89 Nm | 2.28 Nm | 0.87 | 0.97 |
| v4_lock | ankle | 12 V | 1.06 Nm | 2.61 Nm | 0.97 | 0.97 |
