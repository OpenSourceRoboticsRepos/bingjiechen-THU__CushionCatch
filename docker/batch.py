"""Random catching tasks under the three conditions of Table II; writes throws.npz and throws.csv."""
import argparse
import multiprocessing as mp
import os
import tempfile
import time

import numpy as np
import pandas as pd

import common as cc


def work(job):
    t0 = time.time()
    try:
        out = cc.simulate(*job)
    except Exception as exc:  # keep the batch alive and report the throw as an error
        out = {"error": f"throw:{type(exc).__name__}:{exc}"}
    out["seconds"] = time.time() - t0
    return out


def outcome(out, i):
    """Outcome of condition i, with the crash rules of the code's barrier functions."""
    if f"{cc.CONDITIONS[i][0]}:" in out["error"] or out["error"].startswith("throw"):
        return "error"
    if not out["caught"]:
        return "not_caught"
    cy, base = out["cy_poc"][i], out["base_T"][i]
    if not np.isfinite(cy).all():
        return "error"
    if cy[:, 2, 3].min() < cc.Z_MIN:
        return "ground_crash"
    if np.linalg.norm(cy[:, :2, 3] - base, axis=1).min() < cc.D_MIN:
        return "base_crash"
    return "success"


def row(out, i):
    r = {"outcome": outcome(out, i)}
    if out.get("caught"):
        cy, base = out["cy_poc"][i], out["base_T"][i]
        r["z_min"] = cy[:, 2, 3].min()
        r["low_point"] = (cy[:, 2, 3] - cc.CY_L / 2 * abs(cy[:, 2, 2])
                          - cc.CY_R * np.sqrt(np.clip(1 - cy[:, 2, 2]**2, 0, 1))).min()
        r["dist_code_base"] = np.linalg.norm(cy[:, :2, 3] - base, axis=1).min()
        q = out["q_poc"][i]
        moved = q[:, 1:2] * np.column_stack((np.cos(q[:, 0]), np.sin(q[:, 0])))
        r["dist_moved_base"] = np.linalg.norm(cy[:, :2, 3] - moved, axis=1).min()
        r["qd_ratio"] = (np.abs(out["qd_poc"][i]) / QD_MAX).max()
    return r


QD_MAX = np.array([2.5, 2.5, 2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61])


def run(states, measured, procs):
    with mp.get_context("spawn").Pool(procs) as pool:
        return pool.map(work, list(zip(states, measured)), chunksize=4)


def table(outs, states, measured):
    rows = []
    for n, out in enumerate(outs):
        for i, (name, _, _) in enumerate(cc.CONDITIONS):
            rows.append({"throw": n, "condition": name, **row(out, i),
                         **{k: out.get(k) for k in ("caught", "t_opt", "t_catch", "slsqp_ok", "slsqp_status", "min_pos_err",
                                                    "err_pred", "err_true", "err_true_min", "seconds", "error")},
                         "qd_prc_ratio": (out["qd_prc_max"] / QD_MAX).max() if "qd_prc_max" in out else np.nan,
                         **dict(zip(("x", "y", "z", "vx", "vy", "vz"), states[n])),
                         **dict(zip(("mx", "my", "mz", "mvx", "mvy", "mvz"), measured[n]))})
    return pd.DataFrame(rows)


def rates(df):
    t = pd.crosstab(df.condition, df.outcome, normalize="index") * 100
    cols = ["success", "ground_crash", "base_crash", "not_caught", "error"]
    return t.reindex(index=[c[0] for c in cc.CONDITIONS], columns=cols, fill_value=0.0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--procs", type=int, default=2)
    ap.add_argument("--seed", type=int, default=2025)
    args = ap.parse_args()
    out_dir = os.environ.get("OUT_DIR") or tempfile.mkdtemp()
    st, me, draws = cc.sample_throws(args.n, args.seed)
    t0 = time.time()
    results = run(st, me, args.procs)
    frame = table(results, st, me)
    frame.to_csv(os.path.join(out_dir, "throws.csv"), index=False)
    good = [k for k, o in enumerate(results) if "q_opt" in o]
    keys = [k for k in results[good[0]] if k != "error"]
    np.savez_compressed(os.path.join(out_dir, "throws.npz"), index=good, states=st, measured=me,
                        **{k: np.array([results[g][k] for g in good]) for k in keys})
    print(f"throws {args.n} (draws {draws}, seed {args.seed}), wall {time.time() - t0:.0f} s, "
          f"mean {frame.seconds.mean():.2f} s per throw; raw data in {out_dir}")
    print(rates(frame).round(2).to_string())
