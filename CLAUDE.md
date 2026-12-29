# CLAUDE.md

CushionCatch (IROS 2025): a mobile manipulator (Frankie: 2-DoF base + Franka arm) catches a thrown ball with a
cylindrical container and cushions it. Kinematic simulation in Python (roboticstoolbox + Swift). No ROS, no licence file.

## Run
- Upstream: `python robot_catch.py [--no-self-collision-cons] [--no-ground-collision-cons]` (opens a browser page).
  Line 34 has stray text (`]collision flags`), a SyntaxError; the Dockerfile fixes it in the image copy only.
- The initial state of the ball is hard-coded in `__main__` (one active, three commented out).

## Architecture
- `robot_catch.py`: `Catcher`, approach loop (10 ms steps) until the error is below 5 cm, then 16 compliant steps of 50 ms.
- `PRC/`: `ball_kalman.py` (one update), `ball_trajectory.py` (drag model, 2 s), `high_level.py` (SLSQP: catch
  configuration and time), `prc_joint_planner.py` (quintic, or cubic when the time is short).
- `POC/`: `poc_traj_learner.py` (LSTM inference, 16 velocities), `poc_compliant_vel_track.py` (QP with barrier
  constraints: ground = paper 12c, base = paper 12d).
- `Compliance_Learner/`: network, training code (not run here) and weights.

## Things to know
- The ball follows the trajectory predicted from the noisy measurement, not the true one.
- The base barrier uses `robot._T`, which stays at the origin while the base moves with q[0], q[1].
- The approach loop has no bound when the ball is missed.

## Docker (replication)
- `docker build -t osrr/bingjiechen-thu__cushioncatch:demo .`
- `docker run --rm --init --network none osrr/bingjiechen-thu__cushioncatch:demo`
- `docker/common.py`: headless driver and throw sampler; `docker/batch.py`: Table II batch, raw data to `OUT_DIR`;
  `docker/demo.py`: the authors' four states compared with the original script, plus a small batch.
