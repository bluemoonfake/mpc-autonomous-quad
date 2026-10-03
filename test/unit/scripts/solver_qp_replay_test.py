"""Offline replay summaries keep failures and timing denominators visible."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from solver_qp_replay import assemble, condense_for_gurobi, summarize, validate  # noqa: E402


def test_summary_counts_failed_timed_attempts_and_success_only_checks():
    rows = [
        {"solver": "casadi", "scenario": "warm_hover", "success": True,
         "solve_ms": 5.0, "setup_ms": 1.0, "violation": 1e-7,
         "objective_gap": -2e-5, "first_input_gap": 3e-6},
        {"solver": "casadi", "scenario": "warm_hover", "success": False,
         "solve_ms": 12.0, "setup_ms": 2.0, "violation": None,
         "objective_gap": None, "first_input_gap": None},
    ]
    result = summarize(rows, 9.0)[0]
    assert result["samples"] == 2
    assert result["successes"] == 1
    assert result["timed_samples"] == 2
    assert result["solve_p50_ms"] == 8.5
    assert result["over_deadline"] == 1
    assert result["setup_p50_ms"] == 1.5
    assert result["max_violation"] == 1e-7
    assert result["max_abs_objective_gap"] == 2e-5
    assert result["max_first_input_gap"] == 3e-6


def test_condensed_qp_preserves_dynamics_constraints_and_objective():
    def stage():
        return {
            "A": [1.0, 0.0, 0.0, 1.0], "B": [1.0, 2.0], "b": [0.1, 0.0],
            "Q": [2.0, 0.0, 0.0, 4.0], "S": [0.3, -0.2], "R": [3.0],
            "q": [0.5, -0.4], "r": [0.2], "C": [1.0, 0.0], "D": [0.2],
            "lower": [-0.5], "upper": [1.5], "lower_mask": [1.0],
            "upper_mask": [1.0], "state_lower": [0.5, -1.0],
        }

    sample = {"stages": [stage(), stage(), stage()]}
    full = assemble(sample, nx=2, nu=1, horizon=2, rows_per_stage=1)
    h, g, a, lower, upper, transform, offset = condense_for_gurobi(full, sample)
    controls = np.array([0.2, 0.3])
    primal = np.asarray(transform @ controls).reshape(-1) + offset
    full_violation, full_objective = validate(primal, *full[:5])
    reduced_violation, reduced_objective = validate(controls, h, g, a, lower, upper)
    constant = 0.5 * offset @ (full[0] @ offset) + full[1] @ offset
    np.testing.assert_allclose(primal, [0.5, -1.0, 0.8, -0.6, 1.2, 0.0, 0.2, 0.3])
    np.testing.assert_allclose(full_violation, reduced_violation, atol=1e-12)
    np.testing.assert_allclose(full_objective, reduced_objective + constant)
