"""Headless driver around the unmodified CushionCatch classes (robot_catch.Catcher)."""
import contextlib
import io
import os
import sys

import numpy as np
import swift
import torch

sys.path.insert(0, os.getcwd())

_launch, _load = swift.Swift.launch, torch.load
swift.Swift.launch = lambda self, **kw: _launch(self, headless=True, realtime=False)
torch.load = lambda path, **kw: _load(path, map_location="cpu", weights_only=True)

import PRC.high_level as high_level  # noqa: E402
import robot_catch  # noqa: E402
from POC.poc_compliant_vel_track import Vel_tracking  # noqa: E402
from PRC.ball_trajectory import BallTrajectoryPredictor  # noqa: E402

# (name, self-collision constraint 12d, ground constraint 12c)
CONDITIONS = [("general", True, True), ("without_12c", True, False), ("without_12d", False, True)]
AUTHOR_STATES = np.array([
    [0, 2, 2.5, 0, -1.5, 2], [2, 2, 3, -1, -2, 2],
    [-1.5, -1.5, 3, 1.5, 1.5, 1], [-0.8, -0.7, 2.5, 0.6, 1.5, 2]], dtype=float)
T_MAX, N_PRC, N_POC, NOISE = 2.0, 200, 16, 0.05
CAP_R, CAP_Z = 1.2, (0.6, 1.5)
Z_MIN, D_MIN, CY_R, CY_L = 0.1, 0.3, 0.06, 0.2

_slsqp = {}
_minimize = high_level.minimize


def _recording_minimize(*args, **kwargs):
    _slsqp["res"] = _minimize(*args, **kwargs)
    return _slsqp["res"]


high_level.minimize = _recording_minimize


def true_trajectory(state):
    """Noise-free flight of the ball, with the authors' predictor."""
    pred = BallTrajectoryPredictor(K_D=0.0238)
    pred.predict_trajectory(state, (0, T_MAX), np.linspace(0, T_MAX, 201))
    return pred.trajectory


def reachable(state):
    p = true_trajectory(state)[51:]
    r = np.hypot(p[:, 0], p[:, 1])
    return bool(np.any((r <= CAP_R) & (p[:, 2] >= CAP_Z[0]) & (p[:, 2] <= CAP_Z[1])))


def sample_throws(n, seed=2025):
    """n reachable initial states and their noisy measurements; also the number of draws."""
    rng = np.random.default_rng(seed)
    states, draws = [], 0
    while len(states) < n:
        draws += 1
        az, rad = rng.uniform(0, 2 * np.pi), rng.uniform(1, 3)
        s = np.array([rad * np.cos(az), rad * np.sin(az), rng.uniform(2, 3),
                      rng.uniform(-2.5, 2.5), rng.uniform(-2.5, 2.5), rng.uniform(0, 2.5)])
        if reachable(s):
            states.append(s)
    states = np.array(states)
    return states, states + rng.normal(0, NOISE, states.shape), draws


def container(robot, q, end_cy_t):
    return (robot.fkine(q) @ end_cy_t).A


def simulate(state, measured):
    """One throw: approach once, then the compliant phase under each condition."""
    out = {"q_prc": np.full((N_PRC + 1, 9), np.nan), "q_poc": np.full((3, N_POC + 1, 9), np.nan),
           "qd_poc": np.full((3, N_POC, 9), np.nan), "cy_poc": np.full((3, N_POC + 1, 4, 4), np.nan),
           "base_T": np.full((3, N_POC + 1, 2), np.nan), "caught": False, "t_catch": np.nan,
           "err_pred": np.nan, "err_true": np.nan, "err_true_min": np.nan, "min_pos_err": np.nan,
           "cy_catch": np.full(3, np.nan), "vel_cmd": np.full((N_POC, 3), np.nan), "error": ""}
    with contextlib.redirect_stdout(io.StringIO()):
        robot_catch.measure_state = measured
        c = robot_catch.Catcher(state, measured, True, True)
        c.get_desired_state(measured)
        res = _slsqp["res"]
        out.update(q_opt=c.q_f_opt, t_opt=c.t_opt, slsqp_ok=bool(res.success), slsqp_status=res.status)
        c.get_prc_joint_traj()
        c.get_poc_compliant_vel()
        out["vel_cmd"] = c.compliant_vel_traj
        out["qd_prc_max"] = np.abs(c.joint_vel_traj).max(axis=0)
        true = true_trajectory(state)
        out["q_prc"][0] = c.robot.q
        errs, terrs = [], []
        for k in range(N_PRC):
            c.robot_sim_prc()
            out["q_prc"][k + 1] = c.robot.q
            cy = np.asarray(c.end_cy.T)[:3, 3]
            errs.append(c.position_error)
            terrs.append(np.linalg.norm(cy - true[k]))
            if c.position_error <= 5e-2:
                out.update(caught=True, t_catch=k * c.delta_t, err_pred=errs[-1], err_true=terrs[-1], cy_catch=cy)
                break
        out["min_pos_err"], out["err_true_min"] = min(errs), min(terrs)
        if out["caught"]:
            q_catch, sim_t = np.array(c.robot.q), c.sim_t
            for i, (_, self_on, ground_on) in enumerate(CONDITIONS):
                c.robot.q, c.sim_t, c.compliant_step = q_catch.copy(), sim_t, 0
                c.vel_tracking = Vel_tracking(0.1, self_on, ground_on)
                for k in range(N_POC + 1):
                    if k:
                        try:
                            c.robot_sim_poc()
                        except Exception as exc:  # a failed QP is an outcome of the throw, not of the batch
                            out["error"] += f"{CONDITIONS[i][0]}:{k}:{type(exc).__name__};"
                            break
                        out["qd_poc"][i, k - 1] = c.robot.qd
                    out["q_poc"][i, k] = c.robot.q
                    out["cy_poc"][i, k] = container(c.robot, c.robot.q, c.end_cy_T)
                    out["base_T"][i, k] = np.asarray(c.robot._T)[:2, 3]
    return out
