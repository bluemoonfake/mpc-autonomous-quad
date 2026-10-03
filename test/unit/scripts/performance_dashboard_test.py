"""Source-aligned tracking metrics and legacy-log safeguards."""

import json
import sys
from pathlib import Path

import pandas as pd
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
import performance_dashboard as dashboard  # noqa: E402


def test_metrics_require_source_aligned_reference(tmp_path):
    path = tmp_path / "flight.csv"
    frame = pd.DataFrame({
        "timestamp_seconds": [1700000100.0, 1700000100.1, 1700000100.2],
        "measured_position_timestamp_sample_us": [1700000100000000,1700000100100000,1700000100200000],
        "tracking_reference_timestamp_seconds": [1700000100.0,1700000100.1,1700000100.2],
        "measured_x": [0.0, 1.2, 2.0],
        "measured_y": [0.0, 0.0, 0.0],
        "measured_z": [1.0, 1.0, 1.0],
        "reference_x": [0.0, 1.0, 2.0],
        "reference_y": [0.0, 0.0, 0.0],
        "reference_z": [1.0, 1.0, 1.0],
        "reference_alignment": ["source_sample", "cycle_only", "source_sample"],
        "external_mode_active": [1, 1, 1],
        "solve_time_ms": [1.0, 2.0, 3.0],
    })
    frame.to_csv(path, index=False)
    path.with_name("flight_manifest.json").write_text(json.dumps({
        "run_id": "test_run", "environment": "sitl",
        "configured_solver_deadline_ms": 9.0,
    }))
    html, metrics_path = dashboard.build_report(path, tmp_path / "out")
    result = json.loads(metrics_path.read_text())
    assert result["aligned_samples"] == 2
    assert result["rmse_3d_m"] == 0.0
    assert result["configured_solver_deadline_ms"] == 9.0
    assert "plot3d" in html.read_text()

    frame.drop(columns=["reference_alignment"]).to_csv(path, index=False)
    _, metrics_path = dashboard.build_report(path, tmp_path / "legacy")
    legacy = json.loads(metrics_path.read_text())
    assert legacy["metric_status"].startswith("unavailable")
    assert "rmse_3d_m" not in legacy


def test_timestamp_reset_rejected(tmp_path):
    path = tmp_path / "reset.csv"
    pd.DataFrame({
        "timestamp_seconds": [10.0, 9.0],
        "measured_x": [0.0, 0.0],
        "measured_y": [0.0, 0.0],
        "measured_z": [0.0, 0.0],
    }).to_csv(path, index=False)
    try:
        dashboard.load_frame(path)
    except ValueError as error:
        assert "strictly increasing" in str(error)
    else:
        raise AssertionError("timestamp reset accepted")


def aligned_frame():
    timestamp = np.array([1700000000.0, 1700000000.1, 1700000000.2])
    return pd.DataFrame({
        "timestamp_seconds": timestamp,
        "measured_position_timestamp_sample_us": timestamp * 1e6,
        "tracking_reference_timestamp_seconds": timestamp,
        "measured_x": [0., 0., 0.], "measured_y": [0., 0., 0.],
        "measured_z": [2., 2., 2.],
        "reference_x": [0., 0., 0.], "reference_y": [0., 0., 0.],
        "reference_z": [0., 0., 0.],
        "reference_alignment": ["source_sample"] * 3,
        "external_mode_active": [1, 1, 1], "mode_known": [1, 1, 1],
        "solve_time_ms": [1., 12., 2.],
    })


def test_unknown_diagnostics_do_not_justify_xy_tuning(tmp_path):
    frame = aligned_frame()
    path = tmp_path / "run.csv"
    frame.to_csv(path, index=False)
    result = dashboard.metrics(frame, {}, path)
    assert result["rmse_xy_m"] == 0
    assert result["rmse_z_m"] == 2
    assert "deadline_misses" not in result
    assert not any(item["parameter"] == "q_xy / s_xy" for item in result["parameter_assessment"])
    result = dashboard.metrics(frame, {"configured_solver_deadline_ms": 9}, path)
    assert result["deadline_misses"] == 1


def test_kpi_and_error_share_mode_timestamp_and_unique_sample_mask(tmp_path):
    frame = aligned_frame()
    frame.loc[0, "mode_known"] = 0
    frame.loc[1, "tracking_reference_timestamp_seconds"] += .02
    path = tmp_path / "run.csv"
    frame.to_csv(path, index=False)
    result = dashboard.metrics(frame, {}, path)
    data = dashboard.payload(frame, result)["data"]
    assert result["evaluated_samples"] == 1
    assert data["e3d"] == [None, None, 2.0]
    assert data["evaluated"] == [False, False, True]
    frame.loc[:, "mode_known"] = 1
    frame.loc[:, "measured_position_timestamp_sample_us"] = 1700000000000000
    frame.loc[:, "tracking_reference_timestamp_seconds"] = 1700000000
    frame.to_csv(path, index=False)
    result = dashboard.metrics(frame, {}, path)
    assert result["evaluated_samples"] == 1
    assert result["coverage_fraction"] == 1


def test_missing_mode_never_evaluates_tracking(tmp_path):
    frame = aligned_frame().drop(columns=["external_mode_active", "mode_known"])
    path = tmp_path / "run.csv"
    frame.to_csv(path, index=False)
    result = dashboard.metrics(frame, {}, path)
    assert result["aligned_samples"] == 3
    assert result["evaluated_samples"] == 0
    assert result["coverage_fraction"] is None


def test_mission_event_sets_shared_origin_and_runtime_deadline(tmp_path):
    frame = aligned_frame()
    path = tmp_path / "run.csv"
    frame.to_csv(path, index=False)
    manifest = {"mission_events": [{"started_at_utc": "20231114T221320Z", "sha256": "mission-a"}],
                "configured_solver_deadline_ms": 9, "effective_solver_deadline_ms": 7}
    result = dashboard.metrics(frame, manifest, path)
    assert result["time_basis"] == "mission_start_utc"
    assert result["mission"]["sha256"] == "mission-a"
    assert result["configured_solver_deadline_ms"] == 7
    assert result["deadline_source"] == "runtime"
    assert dashboard.payload(frame, result)["data"]["time"][0] == 0


def test_comparison_reports_effective_parameter_changes():
    diff = dashboard.config_differences(
        {"effective_parameters": {"mpc_controller_node": {"q_xy": [80, 550, 2]}}},
        {"effective_parameters": {"mpc_controller_node": {"q_xy": [100, 550, 2]}}},
    )
    assert diff["available"]
    assert diff["baseline_source"] == "runtime_readback"
    assert diff["changed_parameters"]["mpc_controller_node.q_xy"]["candidate"] == [100, 550, 2]
