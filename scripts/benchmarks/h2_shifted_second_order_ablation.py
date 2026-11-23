#!/usr/bin/env python3
"""
scripts/h2_shifted_second_order_ablation.py

Matched-ablation addendum to h2_evaluate_fair_baselines.py.

Fits a 2nd-order LTI model WITH the one-sample (50 ms) discrete command delay
(Model D) on the same calibration profiles and evaluates it on the same
held-out profiles as Models A-C, so that the contribution of model order can
be separated from the contribution of the timing shift:

  shifted 1st-order (Nom.+1Del, Tuned+1Del)  vs.  shifted 2nd-order (Model D)
  unshifted 1st-order (Tuned 1st)            vs.  unshifted 2nd-order (Model C)
"""
import os, sys, glob, json, math
import numpy as np
import scipy.optimize
import scipy.signal

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from h2_evaluate_fair_baselines import (
    get_unbiased_q_meas, simulate_1st_order, simulate_2nd_order, SCRIPTS_ROOT,
)


def delay_one(u):
    ud = np.zeros_like(u)
    ud[1:] = u[:-1]
    return ud


def load(files, leg):
    out = []
    for fp in files:
        u, y = [], []
        with open(fp) as f:
            for line in f:
                d = json.loads(line)
                if d.get("_type") in ("metadata", "metadata_end"):
                    continue
                if "u_cmd_rad" in d and "readback_pwm" in d:
                    u.append(d["u_cmd_rad"])
                    y.append(get_unbiased_q_meas(d, leg))
        if len(u) > 10:
            out.append({"file": os.path.basename(fp), "u": np.array(u), "y": np.array(y)})
    return out


def main():
    cal_k = ["sine_f0.5", "sine_f1.5", "step_pos", "step_neg"]
    held_k = ["sine_f1.0", "sine_f3.0", "gait_replay"]
    bench = os.path.join(SCRIPTS_ROOT, "h1_benchmark")
    report = {}
    for leg in ["FL", "FR", "BL", "BR"]:
        files = sorted(glob.glob(os.path.join(bench, f"h1_hw_{leg}_calf_*.jsonl")))
        cal = load([f for f in files if any(k in f for k in cal_k)], leg)
        held = load([f for f in files if any(k in f for k in held_k)], leg)

        def fit(delay):
            def loss(p):
                tot = 0.0
                for tr in cal:
                    u = delay_one(tr["u"]) if delay else tr["u"]
                    tot += np.mean((tr["y"] - simulate_2nd_order(p, u)) ** 2)
                return tot
            r = scipy.optimize.differential_evolution(loss, bounds=[(5.0, 50.0), (0.2, 2.5)], seed=42)
            return [float(r.x[0]), float(r.x[1])]

        pc, pd = fit(False), fit(True)

        def mae(model):
            return float(np.mean([math.degrees(np.mean(np.abs(tr["y"] - model(tr["u"])))) for tr in held]))

        nom = mae(lambda u: simulate_1st_order(0.040, u))
        nom_del = mae(lambda u: simulate_1st_order(0.040, u, delay_steps=1))
        c = mae(lambda u: simulate_2nd_order(pc, u))
        d = mae(lambda u: simulate_2nd_order(pd, delay_one(u)))
        per = []
        for tr in held:
            per.append({
                "profile": tr["file"],
                "nom_plus_1del": round(math.degrees(np.mean(np.abs(tr["y"] - simulate_1st_order(0.040, tr["u"], delay_steps=1)))), 3),
                "model_c": round(math.degrees(np.mean(np.abs(tr["y"] - simulate_2nd_order(pc, tr["u"])))), 3),
                "model_d": round(math.degrees(np.mean(np.abs(tr["y"] - simulate_2nd_order(pd, delay_one(tr["u"]))))), 3),
            })
        report[leg] = {
            "model_c_wn_zeta": [round(v, 3) for v in pc],
            "model_d_wn_zeta": [round(v, 3) for v in pd],
            "held_out_mean_mae_deg": {
                "nominal_40ms": round(nom, 3), "nominal_plus_1delay": round(nom_del, 3),
                "model_c_unshifted_2nd": round(c, 3), "model_d_shifted_2nd": round(d, 3),
            },
            "red_vs_nominal_pct": {
                "model_c": round((1 - c / nom) * 100, 1), "model_d": round((1 - d / nom) * 100, 1),
                "nominal_plus_1delay": round((1 - nom_del / nom) * 100, 1),
            },
            "model_d_vs_nominal_plus_1delay_pct": round((1 - d / nom_del) * 100, 1),
            "per_held_details": per,
        }
        print(leg, report[leg]["held_out_mean_mae_deg"], report[leg]["red_vs_nominal_pct"],
              "D vs Nom+1Del:", report[leg]["model_d_vs_nominal_plus_1delay_pct"],
              "wn/zeta C", report[leg]["model_c_wn_zeta"], "D", report[leg]["model_d_wn_zeta"])

    out = os.path.join(SCRIPTS_ROOT, "results", "h2", "h2_shifted_second_order_ablation.json")
    with open(out, "w") as fp:
        json.dump(report, fp, indent=2)
    print("saved", out)


if __name__ == "__main__":
    main()

