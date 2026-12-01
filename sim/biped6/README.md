# Choosing the leg layout for a 6-servo biped (rough sketches)

> **Correction (2026-11-25): the results below are not valid.** The MJCF models had no `<compiler angle="radian"/>`, so MuJoCo read
> the joint ranges (written in radians) as degrees and every joint could move only about +-1-2 deg. The robots "shuffled" because their
> joints were almost locked. Fixed in `model.py`, `model_v2.py` and `model_v3.py`; the double-pendulum and one-servo tests had no joint
> ranges and are not affected. New comparison with biped v3 (8 servos) and where the C044s go: see the section at the end.


Two rough MuJoCo sketches with six STS3215 12 V servos ([`model.py`](model.py)): servo blocks of the real size and weighed mass (59 g),
SO-101-style brackets, a torso with the Nano; both about 0.5 kg and 0.22 m to the hip. Detailed parts are drawn only for the layout that wins.

- **roll:** per leg hip roll (sideways) → hip pitch → straight leg → ankle pitch.
- **knee:** per leg hip pitch → thigh → knee → shank → ankle pitch (no sideways joint).

Both were trained the same way ([`env.py`](env.py), [`train.py`](train.py)): PPO on the MacBook CPU, 5 M steps each (~50 min, both in
parallel), with everything from the [training checklist](../../docs/training-checklist.md) (BAM 12 V m5 on all joints, 1-step speed lag,
IMU tilt wander and noise, friction / voltage / mass / floor randomization, delay, pushes). Command: walk forward at 0.15 m/s.

| Layout | Nominal: forward / sideways / fell | Randomized ×20: forward mean (min) | Sideways drift | Falls | Mean power |
|---|---|---|---:|---:|---:|
| roll | +51 cm / −10 cm / no | 48 cm (40) | **9 cm** | 0/20 | **2.9 W** |
| knee | +55 cm / +14 cm / no | 48 cm (37) | 21 cm | 0/20 | 5.0 W |

![frames](compare_frames.png)  Videos: [walk_roll.mp4](walk_roll.mp4), [walk_knee.mp4](walk_knee.mp4).

- **Both walk 10 s without falling, also under randomization and pushes, and cover the same distance** (about 5 cm/s, slower than the
  15 cm/s command; both shuffle more than they step after this short training).
- **The roll layout drifts sideways half as much and uses about 40% less power.** With a sideways hip joint it can shift its weight over
  the standing foot; the knee layout has no sideways joint and holds its knees bent under load all the time.
- **Choice: the roll layout** (hip roll, hip pitch, ankle pitch per leg). These are rough sketches with a short CPU training; the gait
  itself (stepping instead of shuffling, speed) is a job for the longer training on the RTX 3090 and the reward recipe from Microduck.


## Biped v3 (8 servos): where do the two C044s go? (2026-11-25, in progress)

Model from the v3 CAD ([`model_v3.py`](model_v3.py)) with the board rack, two SO-101 plates, two USB boards and the cables on top
(694 g, centre of mass 134 mm). Each joint gets its own BAM model: 12 V **m5**, or C044 **m4** at 5 V (randomized 4.8-5.4 V).

**Gravity load on one leg** ([`static_load.py`](static_load.py), [table](static_load_top0.md)), as a share of the servo's stall torque
(datasheet estimate: 12 V 2.9 Nm, C044 at 5 V 0.72 Nm):

| Joint (stance leg) | Load | C044 there |
|---|---:|---:|
| hip roll (top) | 0.24 Nm, every step | 33% |
| **hip pitch** | 0.06 Nm | **9%** |
| knee, 35 deg / 60 deg bent | 0.07 / 0.15 Nm | 9% / 21% |
| ankle | 0.03-0.05 Nm | 7% |

The hip roll carries the torso and the other leg sideways whenever the robot stands on one leg, so it is the heaviest; the hip pitch
is the lightest. Chosen layout: **C044 at the hip pitch** (also short cables: the 5 V board sits on the torso right above them).
Walking trainings for all-12 V, C044 at the knee, at the hip roll and at the hip pitch (`--variant v3_12v / v3_knee / v3_roll / v3_pitch`)
are running; they show the dynamic loads while walking.

**First walking trainings (3 M steps each, no electronics mass yet)** ([`eval_v3.py`](eval_v3.py), [table](eval_v3_first.md)):
not usable for the comparison. Every policy learned to park a joint on its end stop (mostly the ankle at -0.79 rad with a goal of
-0.89): the servo then pushes at stall torque (3.7-4.0 Nm, duty 0.97) without moving, so it costs nothing in the power term. The
all-12 V policy stood almost still that way (6 cm in 10 s); the others limped, with one ankle locked. On the real robot that is a
servo stalled into a printed stop. Fix in [`env.py`](env.py): goals are clipped 0.05 rad inside the joint range (like the servo's
EEPROM angle limits), and duty above 0.5 is penalised. Retraining as `runs/v3b_*`.

**Retrained with the fix and the electronics mass (`runs/v3b_*`, 3 M steps each, one seed)** ([table](eval_v3b.md)), 20 randomized
episodes of 10 s, command 15 cm/s (150 cm):

| layout | forward, mean (min) | sideways drift | falls | C044 torque mean / p95 |
|---|---:|---:|---:|---:|
| all 12 V | 39 cm (-21) | 72 cm | 1/20 | - |
| C044 at knee | 68 cm (-10) | 77 cm | 7/20 | 0.22 / 0.63 Nm |
| C044 at hip roll | 56 cm (-67) | 131 cm | 2/20 | 0.46 / 1.02 Nm |
| **C044 at hip pitch** | **113 cm (3)** | **35 cm** | **0/20** | 0.29 / 0.90 Nm |

- The end-stop trick is gone (ankle torque 3.7 -> 0.2 Nm mean).
- **C044 at the hip pitch walks best**: furthest, straightest, no falls. Its mean torque (0.29 Nm) is well inside what a C044 at 5 V
  can give; the hip roll C044 needs 60% more.
- Servos still hit full duty 12-31% of the time at the hips, but while swinging at about 4 rad/s (near full speed), not while
  holding weight: the gait is quick and jerky, not overloaded. Videos: `runs/v3b_*/walk_*.mp4`.
- One seed per layout and a crude gait (crouched, shuffling), so the ranking is indicative. Next: a smoother gait (reference
  foot trajectory, stronger action smoothing), several seeds, longer training on the RTX 3090.

## v5 (10 servos, legs on the sides of the box), first walking training (2026-11-30)

`--variant v5_lock` (thigh/hip yaw C046 held at 0), 3 M steps (resumed once from 1.25 M with `train.py --resume`), one seed.
Compared with the v3 C044-at-hip-pitch run ([`eval_versions.py`](eval_versions.py), [table](eval_v5.md)):

| | forward, randomized mean (min) | sideways drift | falls | C044 hip pitch torque mean / p95 | hip roll mean / p95 |
|---|---:|---:|---:|---:|---:|
| v3 (C044 pitch) | 113 cm (3) | 35 cm | 0/20 | 0.29 / 0.90 Nm | 0.90 / 2.34 Nm |
| v5, yaw locked | 138 cm (-91) | 157 cm | 4/20 | 0.86 / 1.60 Nm | 1.81 / 3.40 Nm |

v5 does not walk better yet: on the nominal model it barely moves (-1 cm) and in the randomized runs it drifts and turns away
(157 cm sideways). The wide stance (feet 150 mm apart) makes the servos work much harder: the C044 hip pitch averages 0.86 Nm (its
stall at 5 V is estimated at about 0.72 Nm) and the hip roll peaks at 3.4 Nm. The C046 yaw is idle (0.06 Nm), as expected while it
is locked. One seed and a crude reward, so this is a first look, not a verdict; v6 has the same wide stance.

## v4 (10 servos, box on top, feet 90 mm apart, 120 mm feet), first walking training (2026-11-30)

`--variant v4_lock` (hip yaw C046 held at 0), 3 M steps, one seed, same reward as v3b/v5 ([table](eval_v4.md); v3 and v5 re-evaluated
on the rebuilt meshes, so their numbers moved slightly):

| | nominal forward | randomized forward mean (min) | sideways | falls | C044 hip pitch mean / p95 | hip roll mean / p95 |
|---|---:|---:|---:|---:|---:|---:|
| v3 | 123 cm | 112 cm (17) | 35 cm | 1/20 | 0.29 / 0.89 Nm | 0.90 / 2.35 Nm |
| **v4** | **195 cm** | **155 cm (54)** | 97 cm | **7/20** | 0.48 / 1.11 Nm | 1.02 / 2.19 Nm |
| v5 | -10 cm | 122 cm (-88) | 188 cm | 6/20 | 0.86 / 1.61 Nm | 1.81 / 3.40 Nm |

v4 steps properly and gets furthest (it even beats the 15 cm/s command), with much less servo load than v5, but it falls more
often than v3 (7 of 20 randomized runs) and still drifts sideways (97 cm). The yaw was locked, so it cannot steer yet. Next:
let the yaw free (`--variant v4`), add a heading term to the reward, and train longer / more seeds on the RTX 3090.

### v4 with the hip yaw free (2026-11-30)

`--variant v4`, warm start from `v4_lock` and 3 M more steps (6 M in total), one seed ([table](eval_v4_yaw.md)):

| | randomized forward mean (min) | sideways | falls | C044 hip pitch mean / p95 | hip roll mean / p95 | C046 yaw mean / p95 |
|---|---:|---:|---:|---:|---:|---:|
| v3 | 112 cm (17) | 35 cm | 1/20 | 0.29 / 0.89 Nm | 0.90 / 2.35 Nm | - |
| v4, yaw locked | 155 cm (54) | 97 cm | 7/20 | 0.48 / 1.11 Nm | 1.02 / 2.19 Nm | 0.04 / 0.12 Nm |
| **v4, yaw free** | 73 cm (39) | **18 cm** | 5/20 | **0.18 / 0.53 Nm** | **0.49 / 1.26 Nm** | 0.13 / 0.33 Nm |

With the yaw free it walks much straighter (18 cm drift, the best so far) and far more gently: the C044 hip pitch now stays
well inside its 5 V range and the hip roll load halves. The price: it walks at half the speed and still falls in 5 of 20
randomized runs. The C046 yaw does real work (0.13 Nm mean, p95 0.33 Nm, about 60 % of its 5 V estimate at the peaks).

## v4 with the symmetric-gait reward (`--sym`), 30 Nov 2026

Warm start from `runs/v4_lock` (3 M) to 6 M steps with `train.py --sym`: extra reward for lifting the swing foot on the gait clock,
penalty for a sliding stance foot and for sideways drift from the start line. Run `runs/v4_sym`, table `eval_v4_sym.md`.

| policy | randomized forward | sideways | falls | max foot lift L / R (nominal) |
|---|---:|---:|---:|---|
| v4_lock | 155 cm | 97 cm | 7/20 | 32 / 53 mm |
| v4 (yaw free) | 73 cm | 18 cm | 5/20 | 26 / 33 mm (one leg drags) |
| **v4_sym** | **266 cm** | 77 cm | **0/20** | **37 / 37 mm** |

It walks faster than the 15 cm/s command (speed above the command is not rewarded, but not penalized either). Duty p95 is still 0.97 on
roll, pitch (C044) and ankle, as in v4_lock.

Then the yaw freed (`--variant v4 --sym`, warm start from v4_sym to 9 M): `runs/v4_sym_yaw`, `eval_v4_sym_yaw.md`. No falls (0/20),
188 cm forward, but 94 cm sideways (nominal 123 cm) and the C046 yaw now works hard (0.23 Nm mean, duty p95 0.93). Foot lift 53 / 30 mm.
The drift term is capped at 0.5 m, so past half a metre it no longer pulls back: remove the cap (or penalize heading) next.

## v4 with the Nano IMU errors (`--sym --imu2`), 1 Dec 2026

`--imu2`: IMU mounted up to 6 deg off, 0-20 ms IMU delay, +-2 deg slow tilt wander (docs/training-checklist.md); the drift term is now
uncapped plus a heading term. Warm start from v4_sym to 9 M: `runs/v4_imu`, `eval_v4_imu.md`. Evaluated with the IMU errors on:

| policy (evaluated with --imu2) | randomized forward mean (min) | sideways | falls |
|---|---:|---:|---:|
| v4_sym (trained with a perfect IMU) | 135 cm (-80) | 117 cm | 2/20 |
| **v4_imu** | **259 cm (71)** | **77 cm** | 2/20 |

Still 2/20 falls and 77 cm drift; training episodes were short (ep_len ~150/500) with the harder reward.

## Idle: stand still and breathe (`--idle`), 1 Dec 2026

`train.py --variant v4_lock --idle --imu2 --steps 3000000`: command 0, the torso height follows a slow dip (15 mm every 3 s, the
policy sees the breathing phase as its clock), feet must stay put; with pushes and the Nano IMU errors. Run `runs/v4_idle`,
`idle_eval.py`: 0/20 falls (randomized, pushes, IMU errors), drift 1.3 cm mean (max 2.0), dip 15.3 mm, height error 0.6 mm rms.
