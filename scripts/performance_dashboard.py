#!/usr/bin/env python3
"""Build an offline flight replay and evidence report from recorded telemetry."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd
from datetime import datetime, timezone


ROOT = Path(__file__).resolve().parents[1]
EXPECTED_DEADLINE_MS = 9.0
AXES = ("x", "y", "z")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_manifest(log_path: Path) -> dict:
    path = log_path.with_name(log_path.stem + "_manifest.json")
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def state_coverage(log_path: Path) -> dict:
    path = log_path.with_name(log_path.stem + "_state.csv")
    if not path.is_file():
        return {"state_coverage_status": "unavailable: independent state log absent"}
    frame = pd.read_csv(path)
    if frame.empty or "valid" not in frame:
        return {"state_coverage_status": "unavailable: no state samples"}
    valid = pd.to_numeric(frame["valid"], errors="coerce") == 1
    timestamp = numeric(frame, "timestamp_seconds")
    intervals = np.diff(timestamp)
    positive = intervals[np.isfinite(intervals) & (intervals > 0)]
    threshold = max(0.25, float(np.median(positive)) * 5) if positive.size else 0.25
    return {"state_coverage_status": "available", "state_samples": len(frame),
            "valid_state_samples": int(valid.sum()),
            "valid_state_fraction": float(valid.mean()), "state_log_sha256": sha256(path),
            "state_clock_resets": int(np.count_nonzero(intervals < 0)),
            "state_gap_threshold_seconds": threshold,
            "state_gap_intervals_seconds": [[float(timestamp[k]), float(timestamp[k + 1])]
                                            for k in np.flatnonzero(intervals > threshold)]}


def load_ulog(path: Path) -> pd.DataFrame:
    """Read measured PX4 position/velocity only; ULog setpoints are not mission references."""
    from pyulog import ULog

    log = ULog(str(path))
    pos = log.get_dataset("vehicle_local_position").data
    frame = pd.DataFrame({
        "timestamp_seconds": np.asarray(pos["timestamp"], dtype=float) * 1e-6,
        "measured_x": pos["y"], "measured_y": pos["x"], "measured_z": -pos["z"],
        "measured_vx_m_s": pos["vy"], "measured_vy_m_s": pos["vx"],
        "measured_vz_m_s": -pos["vz"],
    })
    return frame


def load_frame(path: Path) -> pd.DataFrame:
    frame = load_ulog(path) if path.suffix.lower() == ".ulg" else pd.read_csv(path)
    required = {"timestamp_seconds", *(f"measured_{axis}" for axis in AXES)}
    missing = required.difference(frame.columns)
    if frame.empty or missing:
        raise ValueError(f"Empty log or missing measured columns: {sorted(missing)}")
    timestamp = pd.to_numeric(frame["timestamp_seconds"], errors="coerce").to_numpy()
    if not np.all(np.isfinite(timestamp)) or np.any(np.diff(timestamp) <= 0.0):
        raise ValueError("Timestamp must be finite and strictly increasing; split clock resets first")
    return frame


def numeric(frame: pd.DataFrame, column: str) -> np.ndarray:
    if column not in frame:
        return np.full(len(frame), np.nan)
    return pd.to_numeric(frame[column], errors="coerce").to_numpy(dtype=float)


def series(frame: pd.DataFrame, prefix: str, axes=AXES) -> list[np.ndarray]:
    return [numeric(frame, f"{prefix}{axis}") for axis in axes]


def finite_json(values: np.ndarray) -> list[float | None]:
    return [float(value) if math.isfinite(value) else None for value in values]


def evaluation_masks(frame: pd.DataFrame) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    measured = np.stack(series(frame, "measured_"), axis=1)
    reference = np.stack(series(frame, "reference_"), axis=1)
    aligned = (frame["reference_alignment"].eq("source_sample").to_numpy(copy=True)
               if "reference_alignment" in frame else np.zeros(len(frame), dtype=bool))
    sample = numeric(frame, "measured_position_timestamp_sample_us")
    reference_time = numeric(frame, "tracking_reference_timestamp_seconds")
    aligned &= ((sample >= 1e12) & np.isfinite(reference_time) &
                (np.abs(reference_time - sample * 1e-6) <= 2e-6))
    aligned &= np.isfinite(measured).all(axis=1) & np.isfinite(reference).all(axis=1)
    active = numeric(frame, "external_mode_active") == 1
    if "mode_known" in frame:
        active &= numeric(frame, "mode_known") == 1
    evaluated = aligned & active
    # Repeated controller cycles using the same sensor sample are counted once.
    seen = set()
    for index in np.flatnonzero(evaluated):
        if sample[index] in seen:
            evaluated[index] = False
        else:
            seen.add(sample[index])
    return aligned, active, evaluated


def timeline(frame: pd.DataFrame, manifest: dict) -> dict:
    t = numeric(frame, "timestamp_seconds")
    events = manifest.get("mission_events", [])
    usable = []
    for event in events:
        try:
            value = datetime.fromisoformat(event["started_at_utc"].replace("Z", "+00:00"))
            if value.tzinfo is None:
                value = value.replace(tzinfo=timezone.utc)
            seconds = value.timestamp()
            if t[0] - 1 <= seconds <= t[-1]:
                usable.append((seconds, event))
        except (KeyError, ValueError):
            continue
    mission = manifest.get("mission")
    if len(usable) == 1:
        origin, event = usable[0]
        mission = event
        basis = "mission_start_utc"
    else:
        active = np.flatnonzero(numeric(frame, "external_mode_active") == 1)
        origin = t[active[0]] if active.size else t[0]
        basis = "first_observed_mpc_active" if active.size else "recording_start"
    return {"time_origin_seconds": float(origin), "time_basis": basis,
            "mission": mission, "mission_event_count": len(usable)}


def metrics(frame: pd.DataFrame, manifest: dict, log_path: Path) -> dict:
    t = numeric(frame, "timestamp_seconds")
    aligned, active, evaluated = evaluation_masks(frame)
    deadline = manifest.get("effective_solver_deadline_ms")
    if deadline is None:
        deadline = manifest.get("configured_solver_deadline_ms")
    dt = np.diff(t)
    gap_threshold = max(0.25, float(np.median(dt)) * 5) if dt.size else 0.25
    result = {
        "run_id": manifest.get("run_id", log_path.stem),
        "environment": manifest.get("environment", "unknown"),
        "controller": "mpc" if "sequence" in frame else "unknown",
        "source_log": str(log_path.resolve()), "log_sha256": sha256(log_path),
        "samples": len(frame), "duration_seconds": float(t[-1] - t[0]),
        "aligned_samples": int(aligned.sum()), "active_samples": int(active.sum()),
        "evaluated_samples": int(evaluated.sum()),
        "coverage_fraction": float((aligned & active).sum() / active.sum()) if active.any() else None,
        "recording_alignment_fraction": float(aligned.mean()),
        "metric_convention": "unique PX4 position samples with same-time reference, MPC active only",
        "metric_status": "available" if evaluated.any() else "unavailable: no aligned, known-active samples",
        "expected_solver_deadline_ms": EXPECTED_DEADLINE_MS,
        "configured_solver_deadline_ms": deadline,
        "yaml_solver_deadline_ms": manifest.get("configured_solver_deadline_ms"),
        "deadline_source": "runtime" if manifest.get("effective_solver_deadline_ms") is not None else "configured_yaml",
        "configured_parameters_verified_as_effective": manifest.get("effective_parameters_verified", False),
        "mission_events": manifest.get("mission_events", []),
        "config_files": manifest.get("config_files", []),
        "effective_parameters": manifest.get("effective_parameters", {}),
        "source_revision": manifest.get("source_revision", "unknown"),
        "source_dirty": manifest.get("source_dirty"),
        "recording_status": manifest.get("recording_status", "unknown"),
        "validation_level": "recorded data; HITL/real flight acceptance not established",
        "gap_threshold_seconds": gap_threshold,
        "gap_intervals_seconds": [[float(t[k] - t[0]), float(t[k+1] - t[0])]
                                  for k in np.flatnonzero(dt > gap_threshold)],
    }
    result["metric_coverage_status"] = ("sufficient" if result["coverage_fraction"] is not None and result["coverage_fraction"] >= .95
                                        else "partial" if evaluated.any() else "unavailable")
    result.update(timeline(frame, manifest))
    result.update(state_coverage(log_path))
    if evaluated.any():
        error = np.stack(series(frame, "measured_"), axis=1) - np.stack(series(frame, "reference_"), axis=1)
        error = error[evaluated]
        norm = np.linalg.norm(error, axis=1)
        for index, axis in enumerate(AXES):
            result[f"rmse_{axis}_m"] = float(np.sqrt(np.mean(error[:, index] ** 2)))
        result.update({"rmse_xy_m": float(np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1)))),
                       "rmse_3d_m": float(np.sqrt(np.mean(norm ** 2))),
                       "p95_error_3d_m": float(np.quantile(norm, 0.95)),
                       "max_error_3d_m": float(norm.max())})
    solve = numeric(frame, "solve_time_ms")
    solver_scope = active & (numeric(frame, "solver_ran") == 1 if "solver_ran" in frame else True)
    solve_valid = solver_scope & np.isfinite(solve)
    if solve_valid.any():
        result["solve_time_p95_ms"] = float(np.quantile(solve[solve_valid], 0.95))
        result["solve_time_max_ms"] = float(solve[solve_valid].max())
        flags = numeric(frame, "solver_deadline_missed")
        if np.isfinite(flags[solver_scope]).all():
            result["deadline_misses"] = int(np.count_nonzero(flags[solver_scope]))
        elif deadline is not None:
            result["deadline_misses"] = int(np.count_nonzero(solve[solve_valid] > deadline))
            result["deadline_misses_basis"] = "solve_time threshold; deadline flag incomplete"
    status = numeric(frame, "solver_status")
    status_valid = solver_scope & np.isfinite(status)
    if status_valid.any():
        result["solver_nonzero_status_samples"] = int(np.count_nonzero(status[status_valid]))
        result["solver_status_coverage"] = float(status_valid.sum() / solver_scope.sum())
    motor = numeric(frame, "motor_max_normalized")
    motor_valid = active & np.isfinite(motor)
    if "motor_valid" in frame:
        motor_valid &= numeric(frame, "motor_valid") == 1
    if motor_valid.any():
        result["motor_command_near_limit_fraction"] = float(np.mean(motor[motor_valid] >= 0.98))
        result["motor_coverage"] = float(motor_valid.sum() / active.sum())
    result["parameter_assessment"] = assess_parameters(result, frame)
    return result


def assess_parameters(summary: dict, frame: pd.DataFrame) -> list[dict]:
    items = []
    def add(parameter, finding):
        items.append({"parameter": parameter, "finding": finding})
    deadline = summary.get("configured_solver_deadline_ms")
    if deadline is None:
        add("solver_deadline_seconds", "Deadline unavailable; collect run configuration/runtime readback.")
    elif abs(deadline - EXPECTED_DEADLINE_MS) > 1e-6:
        add("solver_deadline_seconds", f"Run deadline is {deadline:g} ms; expected profile is 9 ms. Verify intended configuration.")
    if summary.get("deadline_misses", 0) > 0:
        add("solver workload", "Deadline misses observed. Review CPU load and solve-time tail before reducing horizon/iteration limits.")
    if summary.get("solver_nonzero_status_samples", 0) > 0:
        add("QP feasibility", "Nonzero solver status observed. Review status codes/reference feasibility before increasing tracking weights.")
    saturation = summary.get("motor_command_near_limit_fraction")
    if saturation is not None and saturation >= 0.05:
        add("mission speed/acceleration", "Motor commands near limit in >=5% of valid active samples. Consider reducing speed/acceleration after checking calibration and timing.")
    evidence_ok = (summary.get("motor_coverage", 0) >= 0.95 and
                   summary.get("solver_status_coverage", 0) >= 0.95 and
                   summary.get("deadline_misses") == 0 and
                   summary.get("coverage_fraction", 0) is not None and
                   summary.get("coverage_fraction", 0) >= 0.95 and
                   summary.get("configured_parameters_verified_as_effective", False))
    if summary["metric_status"] != "available":
        add("tracking gains", "No same-time known-active tracking samples; collect valid data before tuning.")
    elif not evidence_ok:
        add("tracking gains", "Parameter direction withheld: alignment, actuator/status coverage or effective configuration is incomplete.")
    elif summary.get("rmse_xy_m", 0) > 1 and saturation is not None and saturation < 0.01 and summary.get("solver_nonzero_status_samples") == 0:
        add("q_xy / s_xy", "XY RMSE exceeds 1 m. After latency/model checks, trial a small position-weight increase in a matched SITL A/B run; inspect overshoot and deadline misses before HITL/real validation.")
    if summary.get("rmse_z_m", 0) > 1:
        add("vertical tracking", "Z RMSE exceeds 1 m. Check thrust calibration, vertical reference and model; Z error alone does not justify XY weight changes.")
    return items


def payload(frame: pd.DataFrame, summary: dict, comparisons: list[dict] | None = None) -> dict:
    t = numeric(frame, "timestamp_seconds")
    sample_us = numeric(frame, "measured_position_timestamp_sample_us")
    preview_offset = numeric(frame, "first_reference_offset_seconds")
    legacy = "reference_alignment" not in frame
    columns = {
        "time": t - summary["time_origin_seconds"],
        "sample_time": np.where(
            sample_us >= 1e12, sample_us * 1e-6 - summary["time_origin_seconds"],
            t - summary["time_origin_seconds"]
        ),
        "preview_time": np.where(
            np.isfinite(preview_offset) & (preview_offset >= 0),
            t + preview_offset - summary["time_origin_seconds"], np.nan
        ),
        "recording_time": t - t[0],
        "px": numeric(frame, "measured_x"), "py": numeric(frame, "measured_y"),
        "pz": numeric(frame, "measured_z"),
        "rx": numeric(frame, "reference_x"), "ry": numeric(frame, "reference_y"),
        "rz": numeric(frame, "reference_z"),
        "nrx": numeric(frame, "reference_now_x"), "nry": numeric(frame, "reference_now_y"),
        "nrz": numeric(frame, "reference_now_z"),
        "prx": numeric(frame, "preview_reference_x"),
        "pry": numeric(frame, "preview_reference_y"),
        "prz": numeric(frame, "preview_reference_z"),
        "vx": numeric(frame, "measured_vx_m_s"), "vy": numeric(frame, "measured_vy_m_s"),
        "vz": numeric(frame, "measured_vz_m_s"),
        "rvx": numeric(frame, "reference_vx_m_s"), "rvy": numeric(frame, "reference_vy_m_s"),
        "rvz": numeric(frame, "reference_vz_m_s"),
        "ax": numeric(frame, "measured_ax_m_s2"), "ay": numeric(frame, "measured_ay_m_s2"),
        "az": numeric(frame, "measured_az_m_s2"),
        "rax": numeric(frame, "reference_ax_m_s2"),
        "ray": numeric(frame, "reference_ay_m_s2"),
        "raz": numeric(frame, "reference_az_m_s2"),
        "cax": numeric(frame, "control_accel_x"),
        "cay": numeric(frame, "control_accel_y"),
        "caz": numeric(frame, "control_accel_z"),
        "solve": numeric(frame, "solve_time_ms"),
        "requested_collective": numeric(frame, "desired_collective_specific_force_m_s2"),
        "px4_thrust_z": numeric(frame, "thrust_z"),
        "motor_max": numeric(frame, "motor_max_normalized"),
        "solver_status": numeric(frame, "solver_status"),
        "active": numeric(frame, "external_mode_active"),
        "mode_known": numeric(frame, "mode_known"),
    }
    if legacy:
        columns["ref_label"] = "Preview reference (legacy, t+dt_first)"
    elif "reference_alignment" in frame:
        columns["ref_label"] = "Tracking reference (source-aligned or cycle-only)"
        columns["aligned"] = [str(item) == "source_sample" for item in frame["reference_alignment"]]
    aligned, active, evaluated = evaluation_masks(frame)
    columns["aligned"] = aligned.tolist()
    columns["evaluated"] = evaluated.tolist()
    columns["active_scope"] = active.tolist()
    columns["ref_label"] = "Tracking reference (same-time)" if not legacy else "Legacy preview (visual only)"
    position = np.stack([columns[key] for key in ("px", "py", "pz")], axis=1)
    reference = np.stack([columns[key] for key in ("rx", "ry", "rz")], axis=1)
    error = position - reference
    for index, axis in enumerate(AXES):
        columns[f"e{axis}"] = np.where(evaluated, error[:, index], np.nan)
    columns["e3d"] = np.where(evaluated, np.linalg.norm(error, axis=1), np.nan)
    if not legacy:
        for key in ("rx", "ry", "rz", "rvx", "rvy", "rvz", "rax", "ray", "raz"):
            columns[key] = np.where(aligned, columns[key], np.nan)
    # New logs declare command freshness explicitly. Legacy commands have unknown freshness.
    for key, flag in (("motor_max", "motor_valid"), ("px4_thrust_z", "thrust_valid")):
        columns[key] = np.where(numeric(frame, flag) == 1, columns[key], np.nan)
    return {"summary": summary, "comparisons": comparisons or [], "data": {
        key: finite_json(value) if isinstance(value, np.ndarray) else value
        for key, value in columns.items()
    }}


def parameter_snapshot(summary: dict) -> tuple[str, dict]:
    runtime = summary.get("effective_parameters", {})
    if runtime:
        return "runtime_readback", {f"{node}.{key}": value for node, params in runtime.items()
                                    for key, value in params.items()}
    snapshot = {}
    for entry in summary.get("config_files", []):
        for node, config in (entry.get("content") or {}).items():
            snapshot.update({f"{node}.{key}": value
                             for key, value in config.get("ros__parameters", {}).items()})
    return "configured_yaml", snapshot


def config_differences(baseline: dict, candidate: dict) -> dict:
    base_kind, base = parameter_snapshot(baseline)
    other_kind, other = parameter_snapshot(candidate)
    return {"baseline_source": base_kind, "candidate_source": other_kind,
            "available": bool(base) and bool(other),
            "changed_parameters": {key: {"baseline": base.get(key), "candidate": other.get(key)}
                                   for key in sorted(base.keys() | other.keys())
                                   if base.get(key) != other.get(key)}}


def load_solver_benchmark(path: Path) -> dict:
    benchmark = json.loads(path.read_text(encoding="utf-8"))
    if (benchmark.get("format") != "mpc-av-solver-replay-v1" or
            benchmark.get("kind") != "offline_deterministic_qp" or
            not isinstance(benchmark.get("summaries"), list)):
        raise ValueError(f"Unsupported solver benchmark artifact: {path}")
    benchmark["artifact_path"] = str(path.resolve())
    benchmark["artifact_sha256"] = sha256(path)
    return benchmark


def build_report(log_path: Path, output_dir: Path,
                 compare_paths: list[Path] | None = None,
                 solver_benchmark_path: Path | None = None) -> tuple[Path, Path]:
    frame = load_frame(log_path)
    manifest = load_manifest(log_path)
    summary = metrics(frame, manifest, log_path)
    output_dir.mkdir(parents=True, exist_ok=True)
    base = Path(str(manifest.get("run_id", log_path.stem))).name
    html_path = output_dir / f"{base}_dashboard.html"
    json_path = output_dir / f"{base}_metrics.json"
    script = (ROOT / "scripts/vendor/plotly-gl3d-2.24.1.min.js").read_text(encoding="utf-8")
    comparisons = []
    for other in compare_paths or []:
        other_frame = load_frame(other)
        other_summary = metrics(other_frame, load_manifest(other), other)
        other_data = payload(other_frame, other_summary)["data"]
        comparisons.append({"summary": other_summary, "time": other_data["sample_time"],
                            "e3d": other_data["e3d"], "data": other_data,
                            "config_differences": config_differences(summary, other_summary)})
    report = payload(frame, summary, comparisons)
    benchmark_path = solver_benchmark_path or output_dir / "solver_replay_latest.json"
    if solver_benchmark_path is not None or benchmark_path.is_file():
        report["solver_benchmark"] = load_solver_benchmark(benchmark_path)
    data = json.dumps(report, ensure_ascii=False, allow_nan=False)
    template = (ROOT / "scripts" / "performance_dashboard_template.html").read_text(
        encoding="utf-8"
    )
    html_path.write_text(template.replace("__PLOTLY_JS__", script).replace(
        "__RUN_DATA_JSON__", data.replace("</", "<\\/")), encoding="utf-8"
    )
    json_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    if log_path.name == "latest_flight.csv":
        (output_dir / "latest_flight_dashboard.html").write_text(html_path.read_text(), encoding="utf-8")
        (output_dir / "latest_flight_metrics.json").write_text(json_path.read_text(), encoding="utf-8")
    return html_path, json_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="Telemetry CSV or PX4 ULog")
    parser.add_argument("--out-dir", type=Path, default=Path("reports"))
    parser.add_argument("--compare", type=Path, action="append", default=[],
                        help="Additional CSV/ULog run; repeat to compare")
    parser.add_argument("--solver-benchmark", type=Path,
                        help="Offline solver replay JSON; default: latest artifact in --out-dir")
    args = parser.parse_args()
    html_path, json_path = build_report(
        args.log, args.out_dir, args.compare, args.solver_benchmark
    )
    print(f"Dashboard: {html_path}\nMetrics: {json_path}")


if __name__ == "__main__":
    main()
