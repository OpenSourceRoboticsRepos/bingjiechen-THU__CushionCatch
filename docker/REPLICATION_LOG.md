---
venue: IROS
year: 2025
repo: bingjiechen-THU__CushionCatch
url: https://github.com/bingjiechen-THU/CushionCatch
commit: 982b005
paper: "CushionCatch: A Compliant Catching Mechanism for Mobile Manipulators via Combined Optimization and Learning"
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/common.py, docker/batch.py, docker/demo.py, docker/run_demo.sh
base_image: python:3.9-slim-bookworm
gpu_required: "no"
data: synthetic (own sampler of throws; network weights bundled; the 302 human demonstrations are not released)
demo: robot_catch.py headless on the authors' 4 initial states under the 3 conditions of Table II, compared with the batch driver, plus 60 random throws
run_command: docker build -t osrr/bingjiechen-thu__cushioncatch:demo . && docker run --rm --init --network none osrr/bingjiechen-thu__cushioncatch:demo
result: partial
result_detail: "2000 own random throws: success 91.30 % (paper 98.70), ground crash 0.35 % (0), base crash 6.35 % (1.05); without (12c) ground crash 19.35 % (13.70); without (12d) base crash 15.95 % (10.40); the ablation ordering is reproduced, the general success rate is below the 95 % threshold; the authors' sampler is not published"
fixes: "stray text on line 34 of robot_catch.py (SyntaxError) removed in the image copy; swift-sim 1.1.0 from PyPI because Swift master needs Python >= 3.10; CPU torch; weights loaded with map_location cpu; Swift launched headless"
image_size: 2.2 GB
build_minutes: 4
work_minutes: 51
date: "2026-12-29"
---

## Summary
The simulation runs headless on a CPU with the authors' planners, network weights and controller. On 2000 random throws, the same for the three conditions, both safety constraints have the effect the paper claims: ground crashes rise from 0.35 to 19.35 % without (12c), base crashes from 6.35 to 15.95 % without (12d). General success is 91.30 %, against 98.70 % in the paper and a threshold of 95 % fixed beforehand. The sampler and evaluation script of Table II are not in the repository, so throws and crash rules are ours and the percentages are not directly comparable. Result: **partial**.

**No licence:** the repository has no licence file, so the image will not be published.

## Repository
- One script simulates one throw: Kalman update, SLSQP catch planner, joint planner, LSTM (inference only), compliant QP.
- **HEAD does not run:** `robot_catch.py` line 34 reads `[0,  0,  0,  1]collision flags`, a SyntaxError. The file parses at 2ec4525; the only later commit to touch it is 92ff0c5 ("update readme").
- Parameters, paper / code: drag 0.0295 / 0.0238; lambda 1.5 / 1.1; minimum catch height 0.5 / 0.6 m; gamma 0.1 / 0.1. The code was used as it is.

## Steps
1. Criterion, sampler and crash rules written before the first run (`criterion.txt` in the scratch folder), not changed since.
2. Build failures: the CPU index alone could not supply a build dependency (fixed with `--extra-index-url`); Swift master needs `spatialgeometry>=1.4.2`, unavailable for Python 3.9 (fixed with `swift-sim==1.1.0`). CUDA wheels and unimported pins left out.
3. `docker/common.py` drives the authors' `Catcher` class; the approach is simulated once and the compliant phase three times from the same catch configuration. For the 4 authors' states and 3 conditions, the final joint vector is identical (difference 0) to that of `robot_catch.py` run as a script, with only its initial-state line replaced.
4. Batch of 2000 throws, 2 processes, 39 min (load average 2.9 to 3.8); then the default demo, exit code 0.

Sampler (ours): release radius 1-3 m, height 2-3 m, horizontal velocity components within 2.5 m/s, vertical 0-2.5 m/s; kept if the true flight has a point with 0.5 < t < 2 s within 1.2 m of the robot axis at 0.6-1.5 m height. Noise 0.05 as in the script. Crash rules: the limits of the code's own barrier functions, during the compliant phase including the catch instant: container centre below 0.1 m, or horizontally closer than 0.3 m to the base position given to the controller. Not caught: no approach below 5 cm in 2 s (the original loop has no bound and would not end).

## Result
| Condition (paper / ours, %) | Success | Ground crash | Base crash | Not caught |
|---|---|---|---|---|
| General | 98.70 / 91.30 | 0.00 / 0.35 | 1.05 / 6.35 | 0.25 / 1.95 |
| Without (12c) | 82.80 / 72.30 | 13.70 / 19.35 | 3.20 / 6.35 | 0.30 / 1.95 |
| Without (12d) | 89.40 / 81.65 | 0.00 / 0.40 | 10.40 / 15.95 | 0.20 / 1.95 |

One throw (0.05 %) ended in an exception in every condition: `ValueError: zero-size array`; its cause was not traced.

| Criterion | Observed | Met |
|---|---|---|
| C1 general success >= 95 % | 91.30 % | **no** |
| C2 general ground crash <= 0.5 % | 0.35 % | yes |
| C3 without (12c): ground crash >= 5 % and >= 5 x general | 19.35 % | yes |
| C4 without (12d): base crash >= general + 5 points | +9.6 points | yes |
| C5 not caught equal in all conditions and <= 2 % | 1.95 % | yes |
| C6 authors' 4 states caught without crash | 4 of 4 | yes |

- In 122 of the 127 general base crashes the container is already within 0.3 m at the catch, before (12d) acts. The planner has no base-distance constraint, so this rate depends on how many throws pass near the robot axis, that is, on the sampler.
- In the 7 general ground crashes the centre drops to 0.083 m at the lowest; the cylinder itself never touches the ground.

Secondary measurements (reported only, not part of the criterion):

- **The catch is tested against the robot's own prediction.** The simulated ball follows the trajectory predicted from one noisy measurement. At the catch instant the container is a median 0.104 m from the true ball (90th percentile 0.167 m); it is within 5 cm in 8.0 % of the throws. Table II-style success therefore does not include the prediction error. A real system updates the filter during the flight; this script does it once.
- **Constraint (12d) uses a fixed base.** The controller receives `robot._T`, which stays at the origin while the base moves through q[0], q[1]. Measured to the moved base, the container comes within 0.3 m in 10.80 % (general), 16.70 % (without 12c) and 27.25 % (without 12d) of the throws. This is a horizontal distance, not a physical collision check.
- Joint speeds: 77.7 % of the approaches exceed a limit of the script's own list (median peak 1.17 times the limit), and so do 76.2 % of the general compliant phases (1.44 times). The simulation does not enforce these limits.
- SLSQP reported no convergence in 128 throws (iteration limit); the code uses the result anyway. 28 of the 39 misses are among them.

## How to reproduce
The image is not published (no licence). With the replication files copied into a clone of the original at 982b005:

```
docker build -t osrr/bingjiechen-thu__cushioncatch:demo .
docker run --rm --init --network none osrr/bingjiechen-thu__cushioncatch:demo
mkdir -p out    # must be writable by uid 1001
docker run --rm --init --network none -v "$PWD/out:/out" -e OUT_DIR=/out \
  osrr/bingjiechen-thu__cushioncatch:demo python docker/batch.py --n 2000 --procs 2
```

`throws.csv` has one row per throw and condition; `throws.npz` has the joint paths, container poses and commands.

## Limitations / notes
- Not attempted: Table I (needs the unreleased demonstrations) and Tables III to VI (real robot).
- One seed (2025) and one sampler; the sensitivity to the sampler was not studied. The paper used 2000 throws per condition.
- The demo's PASS checks the 4 authors' states and the ordering of the ablation, not the 95 % threshold.
- Review (main session): recomputed from `throws.npz` with our own code: all outcome percentages match, 122 of 127 base crashes exist already at the catch, and our own integration of the true ball flight gives a median distance of 0.10 m (within 5 cm in 8 %). **C1 fails because of our sampler rather than the controller:** for the 1838 catches at 0.3 m or more from the base position used by the code, base crashes are 0.27 %. The paper's 98.7 % is therefore plausible with throws that keep away from the robot axis, but this was seen after the runs and does not change the label.
