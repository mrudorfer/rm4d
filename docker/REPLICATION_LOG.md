---
venue: ICRA
year: 2025
repo: mrudorfer__rm4d
url: https://github.com/mrudorfer/rm4d
commit: 970aa03
paper: "RM4D: A Combined Reachability and Inverse Reachability Map for Common 6-/7-Axis Robot Arms by Dimensionality Reduction to 4D"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo.py, docker/replicate.py, docker/independent.py, docker/analyze.py
base_image: python:3.10.16-slim-bookworm
gpu_required: "no"
data: bundled
demo: "small RM4D, 5D and 6D maps, IK ground truth and the base-position example for the Franka, with independent checks"
run_command: "docker build -t osrr/mrudorfer__rm4d:demo . && docker run --init --rm --cpus=2 --memory=6g osrr/mrudorfer__rm4d:demo"
result: partial
result_detail: "RM4D accuracy 96.7 % (UR5e) and 97.0 % (Franka) at 10M samples, 95 % reached at 4M and 3M as in the paper; 5D baseline reaches 95 % at 14M for Franka (paper 15M), not run to 25M; 16 % of the Franka IK solutions behind the ground truth exceed joint limits, mostly by 0.2 deg"
fixes: "package versions pinned; BURG Toolkit import bypassed; equivalent faster collision check and shared sampling in our driver"
image_size: 757 MB
build_minutes: 2
work_minutes: 316
date: "2026-12-31"
---

## Summary

RM4D stores which end-effector poses a robot arm can reach in a 4D table instead of a 5D or 6D one. The repository has the
method, both baselines and the evaluation scripts. We rebuilt the maps for the UR5e and the Franka Panda and measured them against
20,000 poses per setting, labelled by inverse kinematics (IK).

The main claims for RM4D hold: table sizes, number of samples needed, accuracy, and the small effect of limited joints. The result
is `partial` for two reasons. The 5D baseline was not run as far as the paper needs (25M samples for the UR5e). And our check
that IK solutions respect the joint limits failed: upstream does not test this. The effect on the accuracy is small.

## Repository

- `rm4d/`: RM4D, the 6D map of Zacharias et al. and its 5D variant, sampling, robots (pyBullet). MIT licence.
- `experiment_scripts/`: map creation, IK ground truth, accuracy, plots, base-position example. Four grasp files are bundled.
- No maps, evaluation poses or result numbers are published, so paper values marked "curve" were read by eye from Figs. 5 and 6.

## Steps

1. **Criterion** written before the first build (`criterion.txt`), with three dated amendments and one correction. The third
   amendment came after seeing results: one more round, because the UR5e had stopped at 9.5M samples and the criterion needs 10M.
   No threshold changed.
2. **Image**: Python 3.10, pybullet 3.2.7, numpy 1.26.4, scipy 1.14.1. No errors.
3. **Shared sampling.** Our driver gives each sampled configuration to all maps through the authors' `JointSpaceConstructor`
   (seed 42, the upstream default). The upstream script would sample the same sequence once per map.
4. **Speed.** With the upstream collision check the UR5e reached 430 samples/s. We wrote an equivalent check. The first version
   differed in 4 of 60,000 configurations, because it found ground contacts that upstream misses. The final version differs in 0
   of 60,000 (UR5e), and maps of 20,000 samples equal those of upstream `create_map.py` cell by cell for both robots.
5. **IK ground truth.** Upstream reseeds for every pose, so all poses use the same 200 random configurations. We draw them once;
   100 of 100 labels equal upstream `evaluate_ik`.
6. **Runs**: six rounds of 47-51 minutes, two processes, machine load 2-3. UR5e reached 11.5M samples (about 720/s), Franka 18M (about 1,800/s).
   The 6D map was filled for the first 2M samples only.
7. **Base position**: the upstream script needs a display and BURG Toolkit, which it uses only to read and show the scene. We ran
   the same steps without it, with the 2 x 2 m ground area written in the scene file.

## Result

Standard error with 20,000 poses: accuracy 0.12, TPR 0.17, FPR 0.16 points.

| Claim | Paper | Ours | |
|---|---|---|---|
| C1 cells 6D / 5D / RM4D (Franka) | 114,307,200 / 9,525,600 / 1,714,608 | the same | met |
| C2 RM4D below 10k new cells per 1M | before 10M | UR5e in the 7th million (7,794), Franka in the 5th (9,934) | met |
| C2 5D below 10k | about 25M | not reached: UR5e 61,408 at 11M, Franka 16,939 at 18M | **not tested** (needs 25M) |
| C2 6D stays above 10k | up to 100M | 832,481 and 834,882 in the 2nd million | met, only 2M run |
| C3 RM4D accuracy 95 % | 4M UR5e, 3M Franka | 4M, 3M | met |
| C3 5D accuracy 95 % | 25M UR5e, 15M Franka | UR5e 92.0 % at 11.5M; Franka 14M | Franka met, UR5e **not tested** |
| C4 RM4D at 10M, UR5e: accuracy / TPR / FPR | 96.7 / 97.5 / 3.7 (curve) | 96.69 / 97.36 / 3.70 | met |
| C4 RM4D at 10M, Franka | 97.0 / 98 / 3.4 (curve) | 97.00 / 98.12 / 3.55 | met |
| C4 reachable poses | about a third | UR5e 36.6 %, Franka 33.0 % | met |
| C5 5D has lower accuracy than RM4D | yes | 91.98 against 96.75 (UR5e, 11.5M), 95.63 against 97.00 (Franka, 18M) | met |
| C5 5D has higher FPR than RM4D | after about 25M UR5e, 20M Franka (curve) | UR5e 3.14 against 3.79 (lower, 11.5M); Franka 3.92 against 3.92 (equal, 18M) | **not shown**, below the paper's crossing |
| C6 Franka limits 180/166/160/150, TPR at 10M | the same | 98.05 / 98.12 / 98.12 / 98.15 | met |
| C6 FPR at 10M | 180 to 160 almost the same, 150 higher | 3.53 / 3.55 / 3.64 / 3.94 | met |
| C6 accuracy loss from 180 to 150 | 0.2 | 0.25 (96.99 to 96.74) | met |
| C7 800 grasps: combined grid / forward queries | 2.47 s / 0.02 s | 3.94 s / 0.034 s (load 1-2) | met |
| C8 our own indices rebuild the 1M maps | - | 0 cells differ (RM4D and 5D, both robots) | met |
| C8 our own rates against `calculate_accuracy.py` | - | equal | met |
| C8 our own forward kinematics confirms the pose of "reachable" labels | - | all, in all five sets | met |
| C8 at least 99 % of these solutions inside the joint limits | - | UR5e 96.5 %, Franka 84.1 % | **failed** |

**Joint limits.** For the UR5e every such solution is valid after a full turn of a joint, so no label changes. For the Franka the median
excess is 0.2 degrees; 18 of 1,048 exceed 1 degree and none 5 degrees. We searched again with the limits enforced:
33.0 % reachable becomes 32.7 %, and RM4D accuracy at 10M becomes 96.86 % (was 97.00 %). In the Fig. 6 test the loss from 180
to 150 degrees becomes 0.34 points (was 0.25). The paper's conclusion does not change.

**Defects seen in a run**
- `rm4d/robots/base.py:137-140`: IK results are accepted without a joint limit check (above).
- `rm4d/zacharias_map.py:209`: the in-plane angle comes from `arccos`, which gives 0-180 degrees, but the 12 bins cover 360. Bins 7-11
  stayed empty for both robots, so 5/12 of the 6D table cannot be filled, and opposite rotations share a cell. This makes the 6D baseline
  look coarser than described; we did not measure the effect on its accuracy.
- `rm4d/robots/simulator.py`, `bodies_in_collision`: with its 100 mm search distance Bullet missed 4 ground contacts in 60,000 configurations.

**Found by reading only**
- `int()` in the index functions (`reachability_map.py:114,140`, `zacharias5d_map.py:144,155`, `zacharias_map.py:166,177`) rounds towards
  zero, so poses up to 5 cm below the lower limit are put in bin 0 instead of raising `IndexError`. In the 1M poses per robot we saved, none was outside.
- `reachability_map.py:98`: `arccos` without clipping; a value slightly over 1 would give NaN and a `ValueError`, which
  `calculate_accuracy.py:98` does not catch. It did not happen in our runs.
- `zacharias_map.py:134`: the in-plane reference axes use the unseeded `np.random`, so a 6D map cannot be repeated from its seed.
- `create_map.py` has no option for the Franka joint limits, while `draw_plots.py` expects a map folder for each. Following the README, we changed
  the limits only in the ground truth. We do not know if the paper also rebuilt the maps.

Demo output (excerpt):

```
[demo] PASS Table II: cells [114307200, 9525600, 1714608]
[demo] PASS own index, upstream create_map.py: 0 of 18761 filled cells differ, 0 poses outside
[demo] PASS IK shortcut: 100 of 100 labels equal to upstream evaluate_ik (16.5 against 10.1 poses/s)
[demo] PASS IK labels: 138 of 138 reachable poses confirmed
[demo] note: 21 of 138 IK solutions are outside the joint limits (not checked upstream)
[demo] RESULT: PASS (8/8)
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mrudorfer__rm4d.git
cd mrudorfer__rm4d
docker build -t osrr/mrudorfer__rm4d:demo .
docker run --init --rm --cpus=2 --memory=6g osrr/mrudorfer__rm4d:demo      # about 3 minutes
RUN="docker run --init --rm --cpus=2 --memory=6g -u $(id -u):$(id -g) -v <out>:/out osrr/mrudorfer__rm4d:demo python"
$RUN docker/replicate.py ik --robot ur5e --n 20000 --out /out               # about 30 minutes; then --robot franka
                                                                            # with --degrees 166, 180, 160 and 150
$RUN docker/replicate.py maps --robot franka --every 500000 --until 2000000 --keep 1000000 --out /out    # and --robot ur5e
$RUN docker/replicate.py maps --robot franka --every 500000 --until 18000000 --kinds rm4d za5d --out /out # repeat: it resumes
$RUN docker/analyze.py /out 20000
$RUN docker/replicate.py base --map /out/rm4d_franka_joint_42/10000000/rmap.npy --out /out
```
Each call stops after about 50 minutes (`--max-minutes`) and continues when it is started again. The UR5e needs about 4.5 hours for 11.5M samples.

## Limitations / notes

- 20,000 evaluation poses instead of 1M, and at most 18M samples instead of 100M. TPR near 99 % at 100M and the 6D accuracy curves were not
  run. RM4D's TPR was still rising at the end: 97.7 % (UR5e, 11.5M) and 98.8 % (Franka, 18M).
- One map seed (42) and one pose seed (27), both upstream defaults. The spread between seeds was not measured.
- In the grasp example the map calls 661 of the 800 grasps reachable and IK 591; they agree on 636 (80 %), well below the 97 % for random poses.
  The paper gives no number for this. All grasps are close to the ground, which may be the reason; we did not test it.
- `query_time.py` and the two scripts that need BURG Toolkit were not run as they are.

## Reviewer note (2026-12-31)

- Accuracy, TPR and FPR of the five sets at 10M and at the last checkpoint, and the new cells per 1M samples of RM4D, were recomputed from the saved maps and poses with a separately
  written script; they agree (one UR5e pose differs, at a cell border). With checkpoints every 0.5M the 95 % line is first crossed at 3.5M (UR5e) and 2.5M (Franka), consistent with 4M and 3M.
- Forward kinematics from the published Franka geometry (DH parameters) confirms the pose of the first 3,000 "reachable" solutions of each of the four Franka sets.
- The missing joint limit check, the 0-180 degree in-plane angle and the missing limit option of `create_map.py` were confirmed in the source.

## Test of this branch (2027-01-01)

On a second computer (Ubuntu 24.04, CPU only), with an image built from this branch: at most two containers with `--cpus=3 --memory=12g`.
Changes against the tested setup above: the Dockerfile is in `docker/`, `experiment_scripts/data` exists and can be written by the user of the image
(so the README commands work), and `docker/inplane_check.py` and `docker/inplane_angle.patch` are new. The first runs used the image of the
`osrr-replication` branch, which has the same Python files and package versions.

**Same numbers.** The seeds are the same, so these runs show that the results can be repeated on another computer. They are not a second random sample.
Accuracy, TPR and FPR below were computed with a separately written script from the maps and IK solutions of this computer.

| RM4D | first computer | second computer |
|---|---|---|
| Franka, 10M: accuracy / TPR / FPR | 97.00 / 98.12 / 3.55 | 97.00 / 98.12 / 3.55 |
| Franka, limits enforced, 10M: accuracy | 96.86 | 96.86 |
| Franka 180 / 166 / 160 / 150, FPR at 10M | 3.53 / 3.55 / 3.64 / 3.94 | 3.53 / 3.55 / 3.64 / 3.94 |
| First checkpoint with 95 %, Franka / UR5e | 2.5M / 3.5M | 2.5M / 3.5M |
| IK solutions outside the limits, Franka | 1,048 of 6,592, median 0.17 deg, 18 above 1 deg | the same |
| UR5e, 10M: accuracy / TPR / FPR | 96.69 / 97.36 / 3.70 | not run (5M) |

- 5D map, Franka, 10M: 93.66 / 86.97 / 3.05 (read from Fig. 5: 93.6). The 95 % line (14M) was reached only on the first computer.
- UR5e at 5M: RM4D 96.02 / 94.09 / 2.87. The runs of the UR5e stopped there.
- `docker/analyze.py` ran on this data: our own indices rebuild the maps (Franka 4M, UR5e 1M; RM4D and 5D) with 0 different cells, our rates equal those of
  `calculate_accuracy.py`, and our own forward kinematics confirms all reachable labels in the five sets.
- Demo, from a fresh clone of this branch: `RESULT: PASS (8/8)`
- Base position example: 4.1 s for the grid, 0.035 s for the forward queries; the map and IK agree on 636 of 800 grasps, as before.
- README commands in the image, with small `-n`: `create_map.py`, `eval_poses.py` (also `--degrees 150`) and `calculate_accuracy.py` work. The README example of
  `calculate_accuracy.py` names a folder with `n1000000`, but the command before it makes `n100000`. `draw_plots.py` needs all maps and was not run;
  `find_base_position_example.py` stops without BURG Toolkit, as the README says.

**In-plane angle of the 6D map** (`docker/inplane_check.py`). If the gripper turns in steps of 30 degrees about its approach axis, the released code gives the
bins 0 1 2 3 4 5 6 5 4 3 2 1. With the sign of the angle (`docker/inplane_angle.patch`) it gives 0 to 11. Both 6D maps were filled from the same saved poses.
The "released" grid equals the one of `ZachariasMap` in every cell (Franka 4M, UR5e 1M).

| 6D map, 20,000 poses | released: accuracy / TPR / FPR | signed: accuracy / TPR / FPR | paper, accuracy (read from Fig. 5) |
|---|---|---|---|
| Franka, 1M | 68.81 / 5.67 / 0.14 | 67.98 / 3.11 / 0.12 | 68.2 |
| Franka, 2M | 70.41 / 10.80 / 0.29 | 68.95 / 6.17 / 0.19 | 69.7 |
| Franka, 4M | 72.90 / 18.81 / 0.51 | 70.48 / 11.09 / 0.31 | 72.4 |
| UR5e, 1M | 65.05 / 4.66 / 0.13 | 64.33 / 2.57 / 0.07 | 64.7 |

With the signed angle the map has more cells to fill and needs about twice as many samples for the same accuracy. So the released angle makes the baseline
look better here, not worse, and the comparison in favour of RM4D is not weakened. We did not fill a 6D map until it was full.

An approximation for larger numbers: we turned each of the 1M saved UR5e poses by 25, 50 and 100 random angles about the base axis. This is not the same as new
samples. At 100 turns the 6D map has 90.4 % (released) and 85.8 % (signed), and the paper 93 % at 100M samples (read from Fig. 5). The 5D map has 94.6 % at 25 turns and 95.4 % at 50,
which fits the 25M of the paper, but does not replace the run.

The original text of Zacharias et al. (2013), equations 35 to 38, was not available to us, so we could not compare the formula with it.
