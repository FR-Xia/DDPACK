"""Audit the nine standard cases against raw outputs in a fresh run directory."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from analyze import NAMES, table

TOLERANCE = 2e-6


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def load_case(root):
    arrays = [np.loadtxt(root / f"{key}.csv", delimiter=",", ndmin=2)
              for key in ("states", "controls", "time")]
    states, controls, nodes = arrays
    return states, controls[:, :-1], nodes.ravel()


def recompute_objective(data, parameters):
    states, controls, times = data
    error = states - np.asarray(parameters["target"]).reshape(-1, 1)
    q = np.asarray(parameters["Q_s"]).reshape(error.shape[0], error.shape[0])
    qf = np.asarray(parameters["Q_f"]).reshape(q.shape)
    r = np.asarray(parameters["R"]).reshape(controls.shape[0], controls.shape[0])
    stage = (np.sum(error[:, :-1] * (q @ error[:, :-1]), axis=0)
             + np.sum(controls * (r @ controls), axis=0)) / 2
    if parameters["algorithm"] == "penalty_free_time_ddp":
        stage += 1
    terminal = error[:, -1]
    return float(terminal @ qf @ terminal / 2 + np.diff(times) @ stage)


def normalized_difference(matlab, cpp):
    if matlab.shape != cpp.shape or not np.isfinite(matlab).all() or not np.isfinite(cpp).all():
        return None
    return float(np.max(np.abs(matlab - cpp)) / max(1., float(np.max(np.abs(matlab)))))


def metrics(path, native):
    data = read_json(path / "metrics.json")
    return {
        "success": data["success"],
        "status": data["status"],
        "termination_reason": data["termination_reason"],
        "terminal_error": data["terminal_error"],
        "control_violation": data["control_violation" if native else "maximum_control_constraint_violation"],
        "state_violation": data["constraint_violation" if native else "maximum_state_constraint_violation"],
        "euler_residual": data["euler_defect" if native else "absolute_dynamics_defect"],
        "rk4_discrepancy": data["rk4_defect" if native else "high_accuracy_absolute_dynamics_defect"],
        "final_time": data["final_time"],
        "reported_objective": data["returned_cost" if native else "returned_objective"],
        "obstacle_segment_distance": data["minimum_clearance" if native else "minimum_segment_obstacle_clearance"],
        "continuous_distance_bound": data.get("analytic_zoh_clearance_lower_bound"),
        "analytic_terminal_error": data.get("analytic_zoh_terminal_error"),
    }


def timing_rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 45, f"{path}: expected exactly 45 measured solves"
    return rows


def analyze(root):
    folders = {key: root / key for key in ("matlab", "cpp")}
    timings = {key: timing_rows(folder / "timings.csv") for key, folder in folders.items()}
    comparisons, physical = [], []
    for name in NAMES:
        case = {key: folder / name for key, folder in folders.items()}
        p = read_json(case["matlab"] / "parameters.json")
        c = read_json(case["cpp"] / "config.json")
        checks = ["algorithm", "tf", "dt", "max_iterations", "alpha", "epsilon", "rho", "update_epsilon"]
        if name.startswith("obstacle_"):
            checks += ["minimum_time", "maximum_time", "geometric_refinement_iterations",
                       "geometric_refinement_knots", "geometric_control_rate_weight",
                       "geometric_refinement_free_time"]
        mismatches = [key for key in checks if p[key] != c[key]]
        x, u, t = load_case(case["matlab"])
        xc, uc, tc = load_case(case["cpp"])
        result = dict(case=name, settings_match=not mismatches, settings_mismatches=";".join(mismatches),
                      state_difference=normalized_difference(x, xc), control_difference=normalized_difference(u, uc),
                      time_difference=normalized_difference(t, tc), terminal_tolerance=p["terminal_tolerance"])
        m = metrics(case["matlab"], False)
        n = metrics(case["cpp"], True)
        jm, jc = recompute_objective((x, u, t), p), recompute_objective((xc, uc, tc), p)
        objectives_match = np.allclose([jm, jc], [m["reported_objective"], n["reported_objective"]],
                                       atol=1e-9, rtol=1e-9)
        for lang, values, objective in (("matlab", m, jm), ("cpp", n, jc)):
            measured = [r for r in timings[lang] if r["case"] == name]
            assert [int(row["repeat"]) for row in measured] == [1, 2, 3, 4, 5], (lang, name)
            elapsed = [float(row["seconds"]) for row in measured]
            assert np.isfinite(elapsed).all() and min(elapsed) > 0, (lang, name)
            q1, md, q3 = np.quantile(elapsed, (.25, .5, .75))
            successes = sum(row["success"].lower() in {"true", "1"} for row in measured)
            result.update({f"{lang}_q1_s": q1, f"{lang}_median_s": md, f"{lang}_q3_s": q3,
                           f"{lang}_successful_repeats": successes, f"{lang}_status": values["status"]})
            physical.append(dict(case=name, language=lang, terminal_tolerance=p["terminal_tolerance"],
                                 recomputed_objective=objective, **values))
        result.update(matlab_terminal_error=m["terminal_error"], cpp_terminal_error=n["terminal_error"],
                      matlab_time=m["final_time"], cpp_time=n["final_time"],
                      absolute_terminal_error_difference=abs(m["terminal_error"] - n["terminal_error"]),
                      absolute_terminal_time_difference=abs(m["final_time"] - n["final_time"]),
                      absolute_objective_difference=abs(jm - jc), objective_quadrature_pass=bool(objectives_match),
                      median_ratio=result["matlab_median_s"] / result["cpp_median_s"])
        result["strict_pair_pass"] = (not mismatches and objectives_match
                                      and result["matlab_successful_repeats"] == result["cpp_successful_repeats"] == 5
                                      and m["status"] == n["status"] == "converged"
                                      and all(result[k] is not None and result[k] <= TOLERANCE
                                              for k in ("state_difference", "control_difference", "time_difference"))
                                      and abs(jm - jc) <= TOLERANCE * max(1., abs(jm)))
        comparisons.append(result)
    table(root / "comparison.csv", comparisons)
    table(root / "physical_metrics.csv", physical)
    print(f"{sum(row['strict_pair_pass'] for row in comparisons)}/9 strict pairs")
    return all(row["strict_pair_pass"] for row in comparisons)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Run directory containing matlab and cpp outputs")
    raise SystemExit(0 if analyze(parser.parse_args().run) else 2)
