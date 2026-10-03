#!/usr/bin/env python3
"""Replay exported MPC QPs through available offline solver backends."""

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
from importlib import metadata
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import scipy.sparse as sparse


ROOT = Path(__file__).resolve().parents[1]


def package_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def source_revision():
    try:
        revision = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
        dirty = bool(subprocess.check_output(
            ["git", "status", "--porcelain"], cwd=ROOT, text=True,
            stderr=subprocess.DEVNULL
        ).strip())
        return revision, dirty
    except (OSError, subprocess.CalledProcessError):
        return "unknown", None


def summarize(rows, deadline_ms):
    summaries = []
    for solver in dict.fromkeys(row["solver"] for row in rows):
        for scenario in dict.fromkeys(row["scenario"] for row in rows):
            group = [row for row in rows if row["solver"] == solver and row["scenario"] == scenario]
            if not group:
                continue
            solve = [row["solve_ms"] for row in group if row["solve_ms"] is not None]
            setup = [row["setup_ms"] for row in group if row["setup_ms"] is not None]
            successful = [row for row in group if row["success"]]
            violations = [row["violation"] for row in successful if row["violation"] is not None]
            objective_gaps = [abs(row["objective_gap"]) for row in successful
                              if row["objective_gap"] is not None]
            first_input_gaps = [row["first_input_gap"] for row in successful
                                if row["first_input_gap"] is not None]
            summaries.append({
                "solver": solver, "scenario": scenario, "samples": len(group),
                "successes": len(successful), "timed_samples": len(solve),
                "solve_p50_ms": float(np.percentile(solve, 50)) if solve else None,
                "solve_p95_ms": float(np.percentile(solve, 95)) if solve else None,
                "solve_p99_ms": float(np.percentile(solve, 99)) if solve else None,
                "setup_p50_ms": float(np.percentile(setup, 50)) if setup else None,
                "over_deadline": sum(value > deadline_ms for value in solve),
                "max_violation": max(violations) if violations else None,
                "max_abs_objective_gap": max(objective_gaps) if objective_gaps else None,
                "max_first_input_gap": max(first_input_gaps) if first_input_gaps else None,
            })
    return summaries


def matrix(stage, name, rows, columns):
    return np.asarray(stage[name], dtype=float).reshape((rows, columns), order="F")


def assemble(sample, nx, nu, horizon, rows_per_stage):
    stages = sample["stages"]
    if len(stages) != horizon + 1:
        raise ValueError("unexpected stage count")
    state_count = (horizon + 1) * nx
    variable_count = state_count + horizon * nu
    constraint_count = (horizon + 1) * nx + horizon * rows_per_stage
    hessian = sparse.lil_matrix((variable_count, variable_count))
    constraints = sparse.lil_matrix((constraint_count, variable_count))
    gradient = np.zeros(variable_count)
    lower = np.full(constraint_count, -np.inf)
    upper = np.full(constraint_count, np.inf)

    def state_slice(step):
        return slice(step * nx, (step + 1) * nx)

    def input_slice(step):
        return slice(state_count + step * nu, state_count + (step + 1) * nu)

    for step, stage in enumerate(stages):
        x = state_slice(step)
        hessian[x, x] = matrix(stage, "Q", nx, nx)
        gradient[x] = stage["q"]
        if step == horizon:
            continue
        u = input_slice(step)
        cross = matrix(stage, "S", nu, nx)
        hessian[u, x] = cross
        hessian[x, u] = cross.T
        hessian[u, u] = matrix(stage, "R", nu, nu)
        gradient[u] = stage["r"]

        dynamics_row = slice(nx * (step + 1), nx * (step + 2))
        constraints[dynamics_row, state_slice(step + 1)] = sparse.eye(nx)
        constraints[dynamics_row, x] = -matrix(stage, "A", nx, nx)
        constraints[dynamics_row, u] = -matrix(stage, "B", nx, nu)
        lower[dynamics_row] = stage["b"]
        upper[dynamics_row] = stage["b"]

        row_start = (horizon + 1) * nx + step * rows_per_stage
        row = slice(row_start, row_start + rows_per_stage)
        constraints[row, x] = matrix(stage, "C", rows_per_stage, nx)
        constraints[row, u] = matrix(stage, "D", rows_per_stage, nu)
        lower[row] = np.where(stage["lower_mask"], stage["lower"], -np.inf)
        upper[row] = np.where(stage["upper_mask"], stage["upper"], np.inf)

    constraints[:nx, state_slice(0)] = sparse.eye(nx)
    lower[:nx] = stages[0]["state_lower"]
    upper[:nx] = stages[0]["state_lower"]
    return hessian.tocsc(), gradient, constraints.tocsc(), lower, upper, state_count


def validate(primal, hessian, gradient, constraints, lower, upper):
    primal = np.asarray(primal, dtype=float).reshape(-1)
    if not np.all(np.isfinite(primal)):
        return float("inf"), float("inf")
    value = constraints @ primal
    violation = max(float(np.max(np.maximum(lower - value, 0))),
                    float(np.max(np.maximum(value - upper, 0))))
    objective = float(0.5 * primal @ (hessian @ primal) + gradient @ primal)
    return violation, objective


def condense_for_gurobi(problem, sample):
    """Eliminate OCP states while preserving the exported QP objective and bounds."""
    hessian, gradient, constraints, lower, upper, state_count = problem
    stages = sample["stages"]
    horizon = len(stages) - 1
    nx = len(stages[0]["state_lower"])
    nu = len(stages[0]["r"])
    control_count = horizon * nu
    mapping = np.zeros((state_count + control_count, control_count))
    offset = np.zeros(state_count + control_count)
    offset[:nx] = stages[0]["state_lower"]
    mapping[state_count:, :] = np.eye(control_count)
    for step, stage in enumerate(stages[:-1]):
        current = slice(step * nx, (step + 1) * nx)
        following = slice((step + 1) * nx, (step + 2) * nx)
        control = slice(step * nu, (step + 1) * nu)
        transition = matrix(stage, "A", nx, nx)
        mapping[following] = transition @ mapping[current]
        mapping[following, control] += matrix(stage, "B", nx, nu)
        offset[following] = transition @ offset[current] + stage["b"]
    transform = sparse.csc_matrix(mapping)
    reduced_hessian = (transform.T @ hessian @ transform).tocsc()
    reduced_gradient = np.asarray(transform.T @ (hessian @ offset + gradient)).reshape(-1)
    reduced_constraints = (constraints[state_count:] @ transform).tocsc()
    constraint_offset = constraints[state_count:] @ offset
    reduced_lower = lower[state_count:] - constraint_offset
    reduced_upper = upper[state_count:] - constraint_offset
    return (reduced_hessian, reduced_gradient, reduced_constraints,
            reduced_lower, reduced_upper, transform, offset)


def solve_casadi(problem, _absolute_tolerance, _relative_tolerance):
    import casadi as ca

    hessian, gradient, constraints, lower, upper, _ = problem
    h = ca.DM(hessian)
    a = ca.DM(constraints)
    setup_start = time.perf_counter_ns()
    solver = ca.conic("mpc_replay", "qrqp", {"h": h.sparsity(), "a": a.sparsity()},
                      {"print_header": False, "print_iter": False,
                       "print_info": False, "error_on_fail": False})
    setup_seconds = (time.perf_counter_ns() - setup_start) * 1e-9
    start = time.perf_counter_ns()
    result = solver(h=h, g=gradient, a=a, lba=lower, uba=upper)
    elapsed = (time.perf_counter_ns() - start) * 1e-9
    stats = solver.stats()
    return (np.asarray(result["x"]).reshape(-1), setup_seconds, elapsed,
            stats["success"], stats.get("return_status", "unknown"))


def solve_osqp(problem, absolute_tolerance, relative_tolerance):
    import osqp

    hessian, gradient, constraints, lower, upper, _ = problem
    solver = osqp.OSQP()
    setup_start = time.perf_counter_ns()
    solver.setup(P=sparse.triu(hessian).tocsc(), q=gradient, A=constraints,
                 l=lower, u=upper, verbose=False, warm_starting=False,
                 eps_abs=absolute_tolerance, eps_rel=relative_tolerance,
                 max_iter=100000)
    setup_seconds = (time.perf_counter_ns() - setup_start) * 1e-9
    start = time.perf_counter_ns()
    result = solver.solve()
    elapsed = (time.perf_counter_ns() - start) * 1e-9
    return (result.x, setup_seconds, elapsed, result.info.status_val == 1,
            result.info.status)


def solve_gurobi(problem, absolute_tolerance, _relative_tolerance, sample):
    import gurobipy as gp

    setup_start = time.perf_counter_ns()
    (hessian, gradient, constraints, lower, upper,
     transform, offset) = condense_for_gurobi(problem, sample)
    model = gp.Model()
    model.Params.OutputFlag = 0
    model.Params.Threads = 1
    model.Params.Method = 0
    model.Params.FeasibilityTol = absolute_tolerance
    model.Params.OptimalityTol = absolute_tolerance
    variables = model.addMVar(len(gradient), lb=-gp.GRB.INFINITY)
    model.setObjective(0.5 * variables @ hessian @ variables + gradient @ variables)
    finite_lower = np.isfinite(lower)
    finite_upper = np.isfinite(upper)
    model.addMConstr(constraints[finite_lower], variables, ">=", lower[finite_lower])
    model.addMConstr(constraints[finite_upper], variables, "<=", upper[finite_upper])
    setup_seconds = (time.perf_counter_ns() - setup_start) * 1e-9
    start = time.perf_counter_ns()
    model.optimize()
    elapsed = (time.perf_counter_ns() - start) * 1e-9
    primal = np.asarray(transform @ variables.X).reshape(-1) + offset \
        if model.Status == gp.GRB.OPTIMAL else None
    return (primal,
            setup_seconds, elapsed, model.Status == gp.GRB.OPTIMAL, str(model.Status))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="JSON from mpc_solver_benchmark --export-qp")
    parser.add_argument("--backend", choices=("casadi", "osqp", "gurobi", "all"),
                        default="all")
    parser.add_argument("--json-out", type=Path,
                        help="Write a standalone offline benchmark result for the dashboard")
    args = parser.parse_args()
    with open(args.input, encoding="utf-8") as stream:
        payload = json.load(stream)
    if payload.get("format") != "mpc-av-ocp-qp-v1":
        parser.error("unsupported QP export format")
    deadline_ms = 9.0  # This offline reference budget is independent of any flight run.
    rows = []
    unavailable = []
    for sample in payload["samples"]:
        violation = None
        if sample["hpipm_valid"]:
            problem = assemble(sample, payload["state_dimension"],
                               payload["input_dimension"], payload["horizon"],
                               payload["rows_per_stage"])
            violation, _ = validate(sample["hpipm_primal"], *problem[:5])
        rows.append({"solver": "hpipm", "scenario": sample["scenario"],
                     "index": sample["index"], "success": bool(sample["hpipm_valid"]),
                     "formulation": "ocp_qp",
                     "status": str(sample["hpipm_status"]), "setup_ms": None,
                     "solve_ms": sample["hpipm_solve_seconds"] * 1e3,
                     "violation": violation, "objective_gap": None,
                     "first_input_gap": None})
    backends = ("casadi", "osqp", "gurobi") if args.backend == "all" else (args.backend,)
    for name in backends:
        package = {"casadi": "casadi", "osqp": "osqp", "gurobi": "gurobipy"}[name]
        if importlib.util.find_spec(package) is None:
            print(f"{name}: unavailable ({package} is not installed)")
            unavailable.append({"solver": name, "reason": f"{package} is not installed"})
            continue
        timings = []
        setup_timings = []
        successes = 0
        max_violation = 0.0
        max_objective_gap = 0.0
        for sample in payload["samples"]:
            problem = assemble(sample, payload["state_dimension"],
                               payload["input_dimension"], payload["horizon"],
                               payload["rows_per_stage"])
            hessian, gradient, constraints, lower, upper, state_count = problem
            reference = sample["hpipm_primal"]
            reference_violation, reference_objective = validate(
                reference, hessian, gradient, constraints, lower, upper)
            if reference_violation > 1e-3:
                raise ValueError(f"HPIPM export violates QP by {reference_violation:g}")
            arguments = (problem, payload["absolute_tolerance"],
                         payload["relative_tolerance"])
            if name == "gurobi":
                arguments += (sample,)
            primal, setup_seconds, elapsed, success, status = globals()[f"solve_{name}"](
                *arguments)
            timings.append(elapsed * 1e3)
            setup_timings.append(setup_seconds * 1e3)
            row = {"solver": name, "scenario": sample["scenario"],
                   "index": sample["index"], "success": bool(success and primal is not None),
                   "formulation": "condensed_control_qp" if name == "gurobi" else "sparse_ocp_qp",
                   "status": str(status), "setup_ms": setup_seconds * 1e3,
                   "solve_ms": elapsed * 1e3, "violation": None,
                   "objective_gap": None, "first_input_gap": None}
            rows.append(row)
            if not success or primal is None:
                print(f"{name} {sample['scenario']}[{sample['index']}] "
                      f"status={status} setup_ms={setup_seconds * 1e3:.3f} "
                      f"solve_ms={elapsed * 1e3:.3f}")
                continue
            violation, objective = validate(primal, hessian, gradient, constraints, lower, upper)
            first_input_gap = np.linalg.norm(
                primal[state_count:state_count + payload["input_dimension"]] -
                np.asarray(sample["hpipm_first_control"]))
            row.update({"violation": violation,
                        "objective_gap": objective - reference_objective,
                        "first_input_gap": float(first_input_gap)})
            print(f"{name} {sample['scenario']}[{sample['index']}] "
                  f"status={status} setup_ms={setup_seconds * 1e3:.3f} "
                  f"solve_ms={elapsed * 1e3:.3f} violation={violation:.3g} "
                  f"objective_gap={objective - reference_objective:.3g} "
                  f"first_input_gap={first_input_gap:.3g}")
            successes += 1
            max_violation = max(max_violation, violation)
            max_objective_gap = max(max_objective_gap, abs(objective - reference_objective))
        print(f"{name}: success={successes}/{len(timings)} "
              f"setup_p50_ms={np.percentile(setup_timings, 50):.3f} "
              f"p50_ms={np.percentile(timings, 50):.3f} "
              f"p99_ms={np.percentile(timings, 99):.3f} "
              f"over_9ms={sum(value > 9.0 for value in timings)}/{len(timings)} "
              f"max_violation={max_violation:.3g} "
              f"max_objective_gap={max_objective_gap:.3g}")
    if args.json_out:
        revision, dirty = source_revision()
        qp_bytes = Path(args.input).read_bytes()
        benchmark = {
            "format": "mpc-av-solver-replay-v1", "kind": "offline_deterministic_qp",
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "source_revision": revision, "source_dirty": dirty,
            "qp_sha256": hashlib.sha256(qp_bytes).hexdigest(),
            "replay_script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            "qp_samples": len(payload["samples"]), "horizon": payload["horizon"],
            "state_dimension": payload["state_dimension"],
            "input_dimension": payload["input_dimension"],
            "deadline_ms": deadline_ms,
            "methodology": "Deterministic exported QPs, not flight-log replay. HPIPM timings come from the C++ export; Python backends create a fresh solver for every QP. Gurobi uses single-thread primal simplex and eliminates predicted states to fit the restricted license; its setup includes condensing. Setup and solve are separate; shared Python matrix assembly is excluded from both timings.",
            "package_versions": {name: package_version(name)
                                 for name in ("casadi", "osqp", "gurobipy", "numpy", "scipy")},
            "unavailable": unavailable,
            "summaries": summarize(rows, deadline_ms), "samples": rows,
        }
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(benchmark, indent=2, allow_nan=False) + "\n",
                                 encoding="utf-8")
        print(f"Offline benchmark report: {args.json_out}")


if __name__ == "__main__":
    main()
