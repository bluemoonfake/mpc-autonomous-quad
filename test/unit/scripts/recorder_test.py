"""Recorder isolation, freshness, delayed sequence join and crash-safe filenames."""
import csv
import json
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
import rclpy
from std_msgs.msg import Bool
from mpc_controller.msg import MpcTranslationalOutput, ForceAttitudeSetpoint
from px4_msgs.msg import ActuatorMotors
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import SingleThreadedExecutor

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts/recording"))
from record_flight_telemetry import FullFlightTelemetryRecorder


def output(sequence):
    msg = MpcTranslationalOutput()
    msg.sequence = sequence
    msg.header.stamp.sec = 1700000000
    msg.header.stamp.nanosec = sequence * 10000000
    msg.measured_position_timestamp_sample_us = 1700000000000000 + sequence * 10000
    msg.tracking_reference_timestamp_seconds = 1700000000 + sequence * .01
    msg.tracking_reference_valid = True
    msg.first_reference_offset_seconds = .2
    msg.coupled_solver_ran = True
    msg.coupled_solver_valid = True
    return msg


def test_recorder_preserves_existing_file_and_joins_delayed_force(tmp_path):
    rclpy.init(domain_id=87)
    destination = tmp_path / "run.csv"
    destination.write_text("previous run\n")
    node = FullFlightTelemetryRecorder(destination, "sitl", archive_dir=tmp_path / "logs")
    try:
        initial = json.loads(node.output_path.with_name(node.output_path.stem + "_manifest.json").read_text())
        assert initial["recording_status"] == "recording"
        assert destination.read_text() == "previous run\n"
        node._mode_callback(Bool(data=True))
        node._mpc_output_callback(output(1))
        motors = ActuatorMotors()
        motors.timestamp = 1700000000010000
        motors.control = [.5] * 12
        node._motors_callback(motors)
        node._mpc_output_callback(output(2))
        force = ForceAttitudeSetpoint()
        force.sequence = 1
        force.desired_collective_specific_force_m_s2 = 9.81
        force.desired_attitude_wxyz = [1., 0., 0., 0.]
        node._force_attitude_callback(force)
        node._received_at["mode"] = time.monotonic() - 4
        node._latest_motor_timestamp_us = 1700000000000000 - 1000000
        node._mpc_output_callback(output(3))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    rows = list(csv.DictReader(node.output_path.open()))
    assert len(rows) == 3
    assert rows[0]["force_setpoint_sequence"] == "1"
    assert rows[0]["desired_collective_specific_force_m_s2"] == "9.8100"
    assert rows[0]["external_mode_active"] == "1"
    assert rows[0]["motor_valid"] == "0"
    assert rows[0]["motor_max_normalized"] == ""
    assert rows[1]["desired_collective_specific_force_m_s2"] == ""
    assert rows[1]["motor_valid"] == "1"
    assert rows[2]["motor_valid"] == "0"
    assert rows[2]["motor_max_normalized"] == ""
    assert rows[2]["external_mode_active"] == ""
    assert rows[2]["mode_known"] == "0"
    archived = tmp_path / "logs/latest_flight_manifest.json"
    assert json.loads(archived.read_text())["recording_status"] == "finalized"
    assert len(list((tmp_path / "reports").glob('*dashboard.html'))) == 1


def test_mode_transition_is_received_by_late_recorder(tmp_path):
    rclpy.init(domain_id=87)
    publisher_node = Node("mode_test")
    publisher = publisher_node.create_publisher(
        Bool, "/reference_generator_node/external_mode_active/mpc",
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    # No further publish: this verifies the cached transition, not a heartbeat.
    publisher.publish(Bool(data=True))
    recorder = FullFlightTelemetryRecorder(tmp_path / "run.csv", archive_dir=tmp_path / "logs")
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    executor.add_node(recorder)
    try:
        deadline = time.monotonic() + 5
        while not recorder._mode_known and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert recorder._mode_known
        assert recorder._external_mode_active is True
    finally:
        executor.shutdown()
        recorder.destroy_node()
        publisher_node.destroy_node()
        rclpy.shutdown()
