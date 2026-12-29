"""Demo: the authors' script on their four initial states, checked against the batch driver, then a small batch."""
import contextlib
import io
import os
import re
import runpy
import sys
import tempfile

import numpy as np

import batch
import common as cc

FLAGS = {"general": [], "without_12c": ["--no-ground-collision-cons"], "without_12d": ["--no-self-collision-cons"]}


def original(state, seed, flags):
    """robot_catch.py as __main__, headless; only the initial state line is replaced."""
    with open("robot_catch.py", encoding="utf-8") as f:
        src = f.read()
    line = "    initial_state = np.array(" + repr(state.tolist()) + ")"
    src, n = re.subn(r"(?m)^    initial_state = np\.array\(.*$", line, src)
    assert n == 1
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "robot_catch_state.py")
        with open(path, "w", encoding="utf-8") as f:
            f.write(src)
        np.random.seed(seed)
        sys.argv = [path] + flags
        with contextlib.redirect_stdout(io.StringIO()):
            return runpy.run_path(path, run_name="__main__")["catcher"]


if __name__ == "__main__":
    n_throws = int(os.environ.get("N_THROWS", "60"))
    ok = True
    for k, name in enumerate(("left", "front", "right", "behind")):
        s = cc.AUTHOR_STATES[k]
        np.random.seed(k)
        measured = s + np.random.normal(0, cc.NOISE, 6)
        out = cc.simulate(s, measured)
        res = [batch.outcome(out, i) for i in range(3)]
        diff = np.nan
        if out["caught"]:
            diff = max(np.abs(original(s, k, FLAGS[c[0]]).robot.q - out["q_poc"][i, -1]).max()
                       for i, c in enumerate(cc.CONDITIONS))
        r = batch.row(out, 0)
        print(f"[demo] {name:6s} t_opt {out['t_opt']:.3f} s, catch {out['t_catch']:.2f} s, error to predicted ball "
              f"{out['err_pred']:.3f} m, to true ball {out['err_true']:.3f} m, min height {r.get('z_min', np.nan):.3f} m, "
              f"min base distance {r.get('dist_code_base', np.nan):.3f} m, outcomes {res}, "
              f"final q vs original script {diff:.1e}", flush=True)
        ok &= res[0] == "success" and diff < 1e-6
    st, me, _ = cc.sample_throws(n_throws)
    frame = batch.table(batch.run(st, me, 2), st, me)
    rates = batch.rates(frame)
    print(f"[demo] {n_throws} random throws, percent:\n{rates.round(1).to_string()}")
    ok &= rates.loc["without_12c", "ground_crash"] > rates.loc["general", "ground_crash"]
    ok &= rates.loc["without_12d", "base_crash"] > rates.loc["general", "base_crash"]
    print("[demo] RESULT:", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)
