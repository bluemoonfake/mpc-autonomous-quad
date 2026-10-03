#!/usr/bin/env python3
from __future__ import annotations

"""
Full Flight Telemetry & Performance Metrics Recorder for MPC Controller.
Subscribes to:
  - MPC Translational Output (states, reference, solve timing)
  - Force Attitude Setpoint (attitude commands, specific force)
  - PX4 Vehicle Attitude (actual roll, pitch, yaw)
  - PX4 Vehicle Torque Setpoint (tau_phi, tau_theta, tau_psi)
  - PX4 Vehicle Thrust Setpoint (fz, fx, fy)
  - PX4 Actuator Motors (motor outputs)
  - Mode / Status (MPC External Mode Active)

Logs everything into a single synchronized high-rate CSV file.
"""

from collections import deque
import os
import sys
import csv
import math
import time
import argparse
import datetime
import hashlib
import json
import shutil
import signal
import subprocess
from pathlib import Path
import yaml

# ROS message imports use the workspace sourced by make record-start.
_SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS_DIR))


import rclpy
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from telemetry_conventions import frd_ned_to_flu_enu_quaternion, quaternion_to_euler_rad

try:
    from mpc_controller.msg import MpcTranslationalOutput, ForceAttitudeSetpoint, VehicleState
    from std_msgs.msg import Bool
    from px4_msgs.msg import (
        VehicleTorqueSetpoint,
        VehicleThrustSetpoint,
        VehicleAttitude,
        ActuatorMotors
    )
except ImportError as e:
    raise SystemExit(f"ROS/PX4 message imports failed: {e}. Source install/setup.bash first.") from e


def quat_to_euler(q):
    """Convert a project-convention quaternion to Euler angles in degrees."""
    try:
        return tuple(math.degrees(value) for value in quaternion_to_euler_rad(q))
    except (TypeError, ValueError):
        return 0.0, 0.0, 0.0


def _px4_timestamp_us(msg, field):
    """Read a PX4 timestamp without inventing a source timestamp."""
    return int(getattr(msg, field, 0) or 0)


def _header_timestamp_seconds(msg):
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0.0
    return float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9


class FullFlightTelemetryRecorder(Node):
    def __init__(self, output_file_path: Path, environment: str = "unknown",
                 mission: Path | None = None, configs: list[Path] | None = None,
                 archive_dir: Path | None = None, channel_max_age_seconds: float = 0.25):
        super().__init__("flight_telemetry_recorder")
        output_file_path.parent.mkdir(parents=True, exist_ok=True)
        self._started_at = datetime.datetime.now(datetime.timezone.utc)
        self._run_id = self._started_at.strftime("%Y%m%dT%H%M%S%fZ")
        self._archive_dir = archive_dir or Path(__file__).resolve().parents[2] / "logs"
        # A unique file survives crashes and is never truncated by the next run.
        output_file_path = output_file_path.with_name(
            f"{output_file_path.stem}_{self._run_id}{output_file_path.suffix}"
        )
        self.output_path = output_file_path
        self._file = output_file_path.open("x", newline="", encoding="utf-8")
        repo = Path(__file__).resolve().parents[2]
        self._source_revision = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=repo, capture_output=True, text=True
        ).stdout.strip()
        self._source_dirty = bool(subprocess.run(
            ["git", "status", "--porcelain"], cwd=repo, capture_output=True, text=True
        ).stdout.strip())
        self._source_files = {str(path.relative_to(repo)): self._sha256(path)
                              for path in (Path(__file__), repo / "ros2/mpc_node.cpp",
                                           repo / "include/reference/reference_provider.hpp")}
        self._effective_parameters = {}
        self._parameter_requests = []
        self._recording_status = "recording"
        self._mission_events = []
        self._finalized = False
        self._received_at = {}
        self._channel_max_age_seconds = channel_max_age_seconds
        self._mode_known = False
        self._environment = environment
        self._mission = mission
        self._mission_snapshot = (
            {"path": str(mission.resolve()), "sha256": self._sha256(mission),
             "content": json.loads(mission.read_text())}
            if mission is not None and mission.is_file() else None
        )
        self._configs = configs or []
        self._config_files = [
            {"path": str(path.resolve()), "sha256": self._sha256(path),
             "content": yaml.safe_load(path.read_text())}
            for path in self._configs if path.is_file()
        ]
        self._configured_solver_deadline_ms = None
        for path in self._configs:
            if path.is_file():
                params = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
                settings = params.get("mpc_controller_node", {}).get("ros__parameters", {})
                deadline = settings.get("solver_deadline_seconds")
                if deadline is not None:
                    self._configured_solver_deadline_ms = float(deadline) * 1e3

        self.fieldnames = [
            "timestamp_seconds",
            "run_id", "trajectory_id", "sequence", "reference_alignment",
            "measured_position_timestamp_sample_us", "measured_state_publish_timestamp_ns",
            "tracking_reference_timestamp_seconds", "first_reference_offset_seconds",
            "tracking_reference_origin_timestamp_seconds",
            # Lateral & Vertical Positions
            "measured_x", "measured_y", "measured_z",
            "reference_x", "reference_y", "reference_z",
            "reference_now_x", "reference_now_y", "reference_now_z",
            "preview_reference_x", "preview_reference_y", "preview_reference_z",
            # Errors
            "position_error_m",         # XY error (planar)
            "altitude_error_m",         # Z error
            "position_error_3d_m",      # 3D error
            # Velocities
            "measured_vx_m_s", "measured_vy_m_s", "measured_vz_m_s",
            "reference_vx_m_s", "reference_vy_m_s", "reference_vz_m_s",
            "reference_now_vx_m_s", "reference_now_vy_m_s", "reference_now_vz_m_s",
            "preview_reference_vx_m_s", "preview_reference_vy_m_s", "preview_reference_vz_m_s",
            "measured_ax_m_s2", "measured_ay_m_s2", "measured_az_m_s2",
            "reference_ax_m_s2", "reference_ay_m_s2", "reference_az_m_s2",
            "preview_reference_ax_m_s2", "preview_reference_ay_m_s2", "preview_reference_az_m_s2",
            # Torques (Roll, Pitch, Yaw)
            "tau_phi", "tau_theta", "tau_psi",
            # Thrust / Specific Force (Fz)
            "fz", "thrust_x", "thrust_y", "thrust_z",
            "desired_collective_specific_force_m_s2", "force_setpoint_sequence",
            # Attitude Angles (rad & deg) - Full compatibility
            "control_roll_rad", "control_pitch_rad", "control_yaw_rad",
            "measured_roll_rad", "measured_pitch_rad", "measured_yaw_rad",
            "measured_roll_deg", "measured_pitch_deg", "measured_yaw_deg",
            "desired_roll_deg", "desired_pitch_deg", "desired_yaw_deg",
            # Accelerations & Control Inputs
            "control_accel_x", "control_accel_y", "control_accel_z",
            # Solver Performance
            "solve_time_ms", "solver_deadline_missed", "solver_status",
            "solver_valid", "solver_ran", "recovery_active", "callback_execution_ms",
            # Actuator Outputs
            "motor_min_normalized", "motor_max_normalized",
            "motor_1", "motor_2", "motor_3", "motor_4",
            # System Mode
            "external_mode_active",
            # Raw source timing metadata; no cross-clock latency is inferred.
            "torque_timestamp_us", "torque_timestamp_sample_us",
            "thrust_timestamp_us", "thrust_timestamp_sample_us",
            "attitude_timestamp_us", "attitude_timestamp_sample_us",
            "motor_timestamp_us", "motor_timestamp_sample_us",
            "desired_attitude_timestamp_seconds",
            "attitude_frame_convention", "mode_known",
            "measured_sample_age_seconds", "reference_timestamp_delta_seconds",
            "torque_valid", "thrust_valid", "motor_valid", "attitude_valid",
            "torque_receive_age_seconds", "thrust_receive_age_seconds",
            "motor_receive_age_seconds", "attitude_receive_age_seconds"
        ]

        self._writer = csv.DictWriter(self._file, fieldnames=self.fieldnames)
        self._rows_written = 0
        self._writer.writeheader()
        self._file.flush()
        self._pending_rows = deque()
        self._force_by_sequence = {}
        self._state_file_path = output_file_path.with_name(output_file_path.stem + "_state.csv")
        self._state_file = self._state_file_path.open("w", newline="", encoding="utf-8")
        self._state_writer = csv.writer(self._state_file)
        self._state_writer.writerow([
            "timestamp_seconds", "position_timestamp_sample_us", "valid",
            "x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az"
        ])

        # Cache latest telemetry from asynchronous topics
        self._latest_torque = [0.0, 0.0, 0.0]
        self._latest_thrust = [0.0, 0.0, 0.0]
        self._latest_measured_att_deg = [0.0, 0.0, 0.0]
        self._latest_measured_att_rad = [0.0, 0.0, 0.0]
        self._latest_desired_att_deg = [0.0, 0.0, 0.0]
        self._latest_desired_att_rad = [0.0, 0.0, 0.0]
        self._latest_motors = [0.0, 0.0, 0.0, 0.0]
        self._latest_motor_min = 0.0
        self._latest_motor_max = 0.0
        self._external_mode_active = None
        self._latest_torque_timestamp_us = 0
        self._latest_torque_timestamp_sample_us = 0
        self._latest_thrust_timestamp_us = 0
        self._latest_thrust_timestamp_sample_us = 0
        self._latest_attitude_timestamp_us = 0
        self._latest_attitude_timestamp_sample_us = 0
        self._latest_motor_timestamp_us = 0
        self._latest_motor_timestamp_sample_us = 0
        self._latest_desired_attitude_timestamp_seconds = 0.0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 1. Torque Setpoint (tau_phi, tau_theta, tau_psi)
        self.create_subscription(
            VehicleTorqueSetpoint,
            "/fmu/out/vehicle_torque_setpoint",
            self._torque_callback,
            sensor_qos
        )

        # 2. Thrust Setpoint (fz, fx, fy)
        self.create_subscription(
            VehicleThrustSetpoint,
            "/fmu/out/vehicle_thrust_setpoint",
            self._thrust_callback,
            sensor_qos
        )

        # 3. Measured Attitude
        self.create_subscription(
            VehicleAttitude,
            "/fmu/out/vehicle_attitude",
            self._attitude_callback,
            sensor_qos
        )

        # 4. Actuator Motors
        self.create_subscription(
            ActuatorMotors,
            "/fmu/out/actuator_motors",
            self._motors_callback,
            sensor_qos
        )

        # 5. External Mode Status
        self.create_subscription(
            Bool,
            "/reference_generator_node/external_mode_active/mpc",
            self._mode_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )


        # 6. Force Attitude Setpoint from MPC outer loop
        self.create_subscription(
            ForceAttitudeSetpoint,
            "force_attitude_setpoint",
            self._force_attitude_callback,
            10
        )

        # 7. Core MPC Translational Output (drives the main synchronous CSV row)
        self.create_subscription(
            MpcTranslationalOutput,
            "mpc_translational_output",
            self._mpc_output_callback,
            50
        )
        self.create_subscription(VehicleState, "vehicle_state", self._state_callback, 50)

        for entry in self._config_files:
            for node_name, config in (entry["content"] or {}).items():
                names = list(config.get("ros__parameters", {}))
                if names and not node_name.startswith("/"):
                    client = AsyncParameterClient(self, "/" + node_name)
                    self._parameter_requests.append([node_name, names, client, None])
        self._parameter_timer = self.create_timer(0.5, self._capture_parameters)
        self._write_manifest()
        self.get_logger().info(f"Flight Telemetry Recorder started. Writing to: {output_file_path}")

    def _torque_callback(self, msg: VehicleTorqueSetpoint):
        self._received_at["torque"] = time.monotonic()
        self._latest_torque = [float(msg.xyz[0]), float(msg.xyz[1]), float(msg.xyz[2])]
        self._latest_torque_timestamp_us = _px4_timestamp_us(msg, "timestamp")
        self._latest_torque_timestamp_sample_us = _px4_timestamp_us(msg, "timestamp_sample")

    def _thrust_callback(self, msg: VehicleThrustSetpoint):
        self._received_at["thrust"] = time.monotonic()
        self._latest_thrust = [float(msg.xyz[0]), float(msg.xyz[1]), float(msg.xyz[2])]
        self._latest_thrust_timestamp_us = _px4_timestamp_us(msg, "timestamp")
        self._latest_thrust_timestamp_sample_us = _px4_timestamp_us(msg, "timestamp_sample")

    def _attitude_callback(self, msg: VehicleAttitude):
        self._received_at["attitude"] = time.monotonic()
        try:
            # PX4 is body-FRD/world-NED; recorder columns use body-FLU/world-ENU.
            q_flu_enu = frd_ned_to_flu_enu_quaternion(msg.q)
            deg = list(quat_to_euler(q_flu_enu))
        except (TypeError, ValueError):
            deg = [math.nan] * 3
        self._latest_measured_att_deg = deg
        self._latest_measured_att_rad = [math.radians(d) for d in deg]
        self._latest_attitude_timestamp_us = _px4_timestamp_us(msg, "timestamp")
        self._latest_attitude_timestamp_sample_us = _px4_timestamp_us(msg, "timestamp_sample")

    def _motors_callback(self, msg: ActuatorMotors):
        self._received_at["motor"] = time.monotonic()
        m = [float(msg.control[i]) if i < len(msg.control) else 0.0 for i in range(4)]
        self._latest_motors = m
        self._latest_motor_min = min(m) if m else 0.0
        self._latest_motor_max = max(m) if m else 0.0
        self._latest_motor_timestamp_us = _px4_timestamp_us(msg, "timestamp")
        self._latest_motor_timestamp_sample_us = _px4_timestamp_us(msg, "timestamp_sample")

    def _mode_callback(self, msg: Bool):
        self._external_mode_active = bool(msg.data)
        self._mode_known = True
        self._received_at["mode"] = time.monotonic()

    def _capture_parameters(self):
        self._capture_mission_events()
        for request in self._parameter_requests:
            name, keys, client, future = request
            if future is None and client.services_are_ready():
                request[3] = client.get_parameters(keys)
            elif future is not None and future.done() and name not in self._effective_parameters:
                try:
                    self._effective_parameters[name] = dict(zip(
                        keys, map(parameter_value_to_python, future.result().values)
                    ))
                    self._write_manifest()
                except Exception as error:
                    self.get_logger().warn(f"Parameter readback failed for {name}: {error}")

    def _force_attitude_callback(self, msg: ForceAttitudeSetpoint):
        self._force_by_sequence[int(msg.sequence)] = msg
        if len(self._force_by_sequence) > 16:
            self._force_by_sequence.pop(next(iter(self._force_by_sequence)))
        deg = list(quat_to_euler(msg.desired_attitude_wxyz))
        self._latest_desired_att_deg = deg
        self._latest_desired_att_rad = [math.radians(d) for d in deg]
        self._latest_desired_attitude_timestamp_seconds = _header_timestamp_seconds(msg)
        self._complete_pending_row()

    def _state_callback(self, msg: VehicleState):
        self._state_writer.writerow([
            f"{_header_timestamp_seconds(msg):.6f}",
            int(msg.position_timestamp_sample_us), int(msg.valid),
            *msg.position, *msg.velocity, *msg.acceleration,
        ])
        self._state_file.flush()

    def _complete_pending_row(self):
        for _, row in self._pending_rows:
            force = self._force_by_sequence.pop(int(row["sequence"]), None)
            if force is None:
                continue
            row["desired_collective_specific_force_m_s2"] = f"{float(force.desired_collective_specific_force_m_s2):.4f}"
            row["force_setpoint_sequence"] = int(force.sequence)
            row["desired_attitude_timestamp_seconds"] = f"{_header_timestamp_seconds(force):.6f}"
            roll, pitch, yaw = quat_to_euler(force.desired_attitude_wxyz)
            for axis, angle in zip(("roll", "pitch", "yaw"), (roll, pitch, yaw)):
                row[f"desired_{axis}_deg"] = f"{angle:.2f}"
                row[f"control_{axis}_rad"] = f"{math.radians(angle):.6f}"
        self._write_pending_row()

    def _write_pending_row(self, force=False):
        while self._pending_rows:
            received, row = self._pending_rows[0]
            if not force and not row["force_setpoint_sequence"] and time.monotonic() - received < 0.25 and len(self._pending_rows) < 64:
                break
            self._writer.writerow(row)
            self._rows_written += 1
            self._pending_rows.popleft()
        self._file.flush()

    def _mpc_output_callback(self, msg: MpcTranslationalOutput):
        self._write_pending_row()
        # Extract positions depending on message structure version
        if hasattr(msg, 'measured_position') and len(msg.measured_position) >= 3:
            p_meas = [float(x) for x in msg.measured_position[:3]]
            v_meas = [float(x) for x in msg.measured_velocity[:3]]
            a_meas = [float(x) for x in msg.measured_acceleration[:3]]
            p_preview = [float(x) for x in msg.sampled_reference_position[:3]]
            v_preview = [float(x) for x in msg.sampled_reference_velocity[:3]]
            a_preview = [float(x) for x in msg.sampled_reference_acceleration[:3]]
            p_now = [float(x) for x in msg.current_reference_position[:3]]
            v_now = [float(x) for x in msg.current_reference_velocity[:3]]
            aligned = bool(msg.tracking_reference_valid)
            p_ref = list(msg.tracking_reference_position[:3]) if aligned else p_now
            v_ref = list(msg.tracking_reference_velocity[:3]) if aligned else v_now
            a_ref = list(msg.tracking_reference_acceleration[:3]) if aligned else list(
                msg.current_reference_acceleration[:3]
            )
        elif hasattr(msg, 'measured_state') and len(msg.measured_state) >= 6:
            p_meas = [float(x) for x in msg.measured_state[:3]]
            v_meas = [float(x) for x in msg.measured_state[3:6]]
            a_meas = [math.nan] * 3
            p_preview = [float(x) for x in msg.first_reference_state[:3]]
            v_preview = [float(x) for x in msg.first_reference_state[3:6]]
            a_preview = [math.nan] * 3
            p_now, v_now, a_ref = p_preview, v_preview, [math.nan] * 3
            p_ref, v_ref, aligned = p_now, v_now, False
        else:
            return

        u_ctrl = [float(x) for x in msg.control_input[:3]] if hasattr(msg, 'control_input') else [0.0, 0.0, 0.0]

        # Calculate errors
        err_xy = math.hypot(p_meas[0] - p_ref[0], p_meas[1] - p_ref[1]) if aligned else math.nan
        err_z = p_meas[2] - p_ref[2] if aligned else math.nan
        err_3d = math.hypot(err_xy, err_z) if aligned else math.nan

        t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t_sec == 0.0:
            t_sec = time.time()

        solve_time = getattr(msg, 'solve_time_seconds', 0.0) * 1e3
        deadline_missed = int(getattr(msg, 'solver_deadline_missed', False))
        status = getattr(msg, 'coupled_solver_status', 0)

        # The publisher sends a heartbeat in addition to latched transitions.
        mode_known = self._mode_known and time.monotonic() - self._received_at.get("mode", -math.inf) <= 3.0
        # Build row
        row = {
            "timestamp_seconds": f"{t_sec:.6f}",
            "run_id": self._run_id,
            "trajectory_id": int(getattr(msg, "trajectory_id", 0)),
            "sequence": int(getattr(msg, "sequence", 0)),
            "reference_alignment": "source_sample" if aligned else "cycle_only",
            "measured_position_timestamp_sample_us": int(
                getattr(msg, "measured_position_timestamp_sample_us", 0)
            ),
            "measured_state_publish_timestamp_ns": int(
                getattr(msg, "measured_state_publish_timestamp_ns", 0)
            ),
            "tracking_reference_timestamp_seconds": (
                f"{msg.tracking_reference_timestamp_seconds:.6f}" if aligned else ""
            ),
            "tracking_reference_origin_timestamp_seconds": (
                f"{msg.tracking_reference_origin_timestamp_seconds:.6f}" if aligned else ""
            ),
            "first_reference_offset_seconds": f"{msg.first_reference_offset_seconds:.6f}",
            "measured_x": f"{p_meas[0]:.4f}",
            "measured_y": f"{p_meas[1]:.4f}",
            "measured_z": f"{p_meas[2]:.4f}",
            "reference_x": f"{p_ref[0]:.4f}",
            "reference_y": f"{p_ref[1]:.4f}",
            "reference_z": f"{p_ref[2]:.4f}",
            "reference_now_x": f"{p_now[0]:.4f}",
            "reference_now_y": f"{p_now[1]:.4f}",
            "reference_now_z": f"{p_now[2]:.4f}",
            "preview_reference_x": f"{p_preview[0]:.4f}",
            "preview_reference_y": f"{p_preview[1]:.4f}",
            "preview_reference_z": f"{p_preview[2]:.4f}",
            "position_error_m": f"{err_xy:.4f}" if aligned else "",
            "altitude_error_m": f"{err_z:.4f}" if aligned else "",
            "position_error_3d_m": f"{err_3d:.4f}" if aligned else "",
            "measured_vx_m_s": f"{v_meas[0]:.4f}",
            "measured_vy_m_s": f"{v_meas[1]:.4f}",
            "measured_vz_m_s": f"{v_meas[2]:.4f}",
            "reference_vx_m_s": f"{v_ref[0]:.4f}",
            "reference_vy_m_s": f"{v_ref[1]:.4f}",
            "reference_vz_m_s": f"{v_ref[2]:.4f}",
            "reference_now_vx_m_s": f"{v_now[0]:.4f}",
            "reference_now_vy_m_s": f"{v_now[1]:.4f}",
            "reference_now_vz_m_s": f"{v_now[2]:.4f}",
            "preview_reference_vx_m_s": f"{v_preview[0]:.4f}",
            "preview_reference_vy_m_s": f"{v_preview[1]:.4f}",
            "preview_reference_vz_m_s": f"{v_preview[2]:.4f}",
            "measured_ax_m_s2": f"{a_meas[0]:.4f}",
            "measured_ay_m_s2": f"{a_meas[1]:.4f}",
            "measured_az_m_s2": f"{a_meas[2]:.4f}",
            "reference_ax_m_s2": f"{a_ref[0]:.4f}",
            "reference_ay_m_s2": f"{a_ref[1]:.4f}",
            "reference_az_m_s2": f"{a_ref[2]:.4f}",
            "preview_reference_ax_m_s2": f"{a_preview[0]:.4f}",
            "preview_reference_ay_m_s2": f"{a_preview[1]:.4f}",
            "preview_reference_az_m_s2": f"{a_preview[2]:.4f}",
            "tau_phi": f"{self._latest_torque[0]:.6f}",
            "tau_theta": f"{self._latest_torque[1]:.6f}",
            "tau_psi": f"{self._latest_torque[2]:.6f}",
            "fz": f"{self._latest_thrust[2]:.6f}",
            "thrust_x": f"{self._latest_thrust[0]:.6f}",
            "thrust_y": f"{self._latest_thrust[1]:.6f}",
            "thrust_z": f"{self._latest_thrust[2]:.6f}",
            "desired_collective_specific_force_m_s2": "",
            "force_setpoint_sequence": "",
            "control_roll_rad": "", "control_pitch_rad": "", "control_yaw_rad": "",
            "measured_roll_rad": f"{getattr(self, '_latest_measured_att_rad', [0,0,0])[0]:.6f}",
            "measured_pitch_rad": f"{getattr(self, '_latest_measured_att_rad', [0,0,0])[1]:.6f}",
            "measured_yaw_rad": f"{getattr(self, '_latest_measured_att_rad', [0,0,0])[2]:.6f}",
            "measured_roll_deg": f"{self._latest_measured_att_deg[0]:.2f}",
            "measured_pitch_deg": f"{self._latest_measured_att_deg[1]:.2f}",
            "measured_yaw_deg": f"{self._latest_measured_att_deg[2]:.2f}",
            "desired_roll_deg": "", "desired_pitch_deg": "", "desired_yaw_deg": "",
            "control_accel_x": f"{u_ctrl[0]:.4f}",
            "control_accel_y": f"{u_ctrl[1]:.4f}",
            "control_accel_z": f"{u_ctrl[2]:.4f}",
            "solve_time_ms": f"{solve_time:.3f}",
            "solver_deadline_missed": deadline_missed,
            "solver_status": status,
            "solver_valid": int(getattr(msg, "coupled_solver_valid", False)),
            "solver_ran": int(getattr(msg, "coupled_solver_ran", False)),
            "recovery_active": int(getattr(msg, "recovery_command_active", False)),
            "callback_execution_ms": f"{float(getattr(msg, 'callback_execution_seconds', 0.0))*1e3:.3f}",
            "motor_min_normalized": f"{getattr(self, '_latest_motor_min', 0.0):.4f}",
            "motor_max_normalized": f"{getattr(self, '_latest_motor_max', 0.0):.4f}",
            "motor_1": f"{self._latest_motors[0]:.4f}",
            "motor_2": f"{self._latest_motors[1]:.4f}",
            "motor_3": f"{self._latest_motors[2]:.4f}",
            "motor_4": f"{self._latest_motors[3]:.4f}",
            "external_mode_active": (int(self._external_mode_active) if mode_known else ""),
            "mode_known": int(mode_known),
            "measured_sample_age_seconds": (t_sec - msg.measured_position_timestamp_sample_us * 1e-6
                if msg.measured_position_timestamp_sample_us >= 1000000000000 else ""),
            "reference_timestamp_delta_seconds": (msg.tracking_reference_timestamp_seconds -
                msg.measured_position_timestamp_sample_us * 1e-6 if aligned else ""),
            "torque_timestamp_us": self._latest_torque_timestamp_us,
            "torque_timestamp_sample_us": self._latest_torque_timestamp_sample_us,
            "thrust_timestamp_us": self._latest_thrust_timestamp_us,
            "thrust_timestamp_sample_us": self._latest_thrust_timestamp_sample_us,
            "attitude_timestamp_us": self._latest_attitude_timestamp_us,
            "attitude_timestamp_sample_us": self._latest_attitude_timestamp_sample_us,
            "motor_timestamp_us": self._latest_motor_timestamp_us,
            "motor_timestamp_sample_us": self._latest_motor_timestamp_sample_us,
            "desired_attitude_timestamp_seconds": "",
            "attitude_frame_convention": "body_flu_to_world_enu"
        }

        channel_columns = {
            "torque": ["tau_phi", "tau_theta", "tau_psi"],
            "thrust": ["fz", "thrust_x", "thrust_y", "thrust_z"],
            "motor": ["motor_min_normalized", "motor_max_normalized", "motor_1", "motor_2", "motor_3", "motor_4"],
            "attitude": [f"measured_{axis}_{unit}" for axis in ("roll", "pitch", "yaw") for unit in ("rad", "deg")],
        }
        for channel, columns in channel_columns.items():
            age = time.monotonic() - self._received_at.get(channel, -math.inf)
            row[channel + "_receive_age_seconds"] = age if math.isfinite(age) else ""
            source_us = getattr(self, f"_latest_{channel}_timestamp_us", 0)
            source_age = t_sec - source_us * 1e-6 if source_us >= 1000000000000 else math.inf
            valid = (0.0 <= age <= self._channel_max_age_seconds and
                     0.0 <= source_age <= self._channel_max_age_seconds and
                     all(math.isfinite(float(row[column])) for column in columns))
            row[channel + "_valid"] = int(valid)
            if not valid:
                for column in columns:
                    row[column] = ""
        self._pending_rows.append((time.monotonic(), row))
        self._complete_pending_row()

    def destroy_node(self):
        if self._finalized:
            return
        self._finalized = True
        try:
            self._write_pending_row(force=True)
            self._file.flush()
            os.fsync(self._file.fileno())
            self._state_file.flush()
            os.fsync(self._state_file.fileno())
            self._recording_status = "finalized"
            self._write_manifest()
            self._file.close()
            self._state_file.close()
            if self._rows_written > 0:
                self._archive_dir.mkdir(parents=True, exist_ok=True)
                archive_file = self._archive_dir / f"flight_telemetry_{self._run_id}.csv"
                for suffix in (".csv", "_state.csv", "_manifest.json"):
                    source = self.output_path if suffix == ".csv" else self.output_path.with_name(self.output_path.stem + suffix)
                    target = archive_file if suffix == ".csv" else archive_file.with_name(archive_file.stem + suffix)
                    shutil.copy2(source, target)
                    latest = self._archive_dir / ("latest_flight" + suffix)
                    temporary = latest.with_name(latest.name + ".tmp")
                    shutil.copy2(source, temporary)
                    temporary.replace(latest)
                self.get_logger().info(f"Flight telemetry archived to: {archive_file}")
                dashboard = Path(__file__).resolve().parents[1] / "performance_dashboard.py"
                try:
                    report = subprocess.run(
                        [sys.executable, str(dashboard), str(archive_file), "--out-dir",
                         str(self._archive_dir.parent / "reports")],
                        capture_output=True, text=True, timeout=30
                    )
                    if report.returncode == 0:
                        self.get_logger().info(report.stdout.strip())
                    else:
                        self.get_logger().warn(f"Automatic dashboard failed; log preserved: {report.stderr.strip()}")
                except subprocess.TimeoutExpired:
                    self.get_logger().warn("Automatic dashboard timed out; log preserved")
        except Exception as error:
            self.get_logger().error(f"Finalize failed; original run preserved at {self.output_path}: {error}")
        finally:
            self._file.close()
            self._state_file.close()
        super().destroy_node()

    @staticmethod
    def _sha256(path: Path):
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        return digest.hexdigest()

    def _capture_mission_events(self):
        path = self.output_path.parent / "mission_events.tsv"
        if not path.is_file():
            return
        known = {(item["started_at_utc"], item["sha256"]) for item in self._mission_events}
        for line in path.read_text(encoding="utf-8").splitlines():
            fields = line.split("\t")
            if len(fields) != 4 or fields[0] < self._started_at.strftime("%Y%m%dT%H%M%SZ") or (fields[0], fields[3]) in known:
                continue
            event = dict(zip(("started_at_utc", "controller", "path", "sha256"), fields))
            mission_path = Path(event["path"])
            if mission_path.is_file() and self._sha256(mission_path) == event["sha256"]:
                event["content"] = json.loads(mission_path.read_text())
                event["snapshot_status"] = "hash_verified"
            else:
                event["snapshot_status"] = "unavailable_or_changed"
            self._mission_events.append(event)

    def _write_manifest(self):
        repo = Path(__file__).resolve().parents[2]
        self._capture_mission_events()
        manifest = {
            "schema_version": 2,
            "run_id": self._run_id,
            "environment": self._environment,
            "source_revision": self._source_revision or "unknown",
            "source_dirty": self._source_dirty,
            "source_files_sha256": self._source_files,
            "mission": self._mission_snapshot,
            "mission_events": self._mission_events,
            "config_files": self._config_files,
            "configured_solver_deadline_ms": self._configured_solver_deadline_ms,
            "effective_parameters_verified": (bool(self._effective_parameters.get("mpc_controller_node")) and
                all(value is not None for value in self._effective_parameters["mpc_controller_node"].values())),
            "channel_max_age_seconds": self._channel_max_age_seconds,
            "mode_heartbeat_timeout_seconds": 3.0,
            "effective_parameters": self._effective_parameters,
            "effective_solver_deadline_ms": (self._effective_parameters.get("mpc_controller_node", {}).get("solver_deadline_seconds") * 1000
                if self._effective_parameters.get("mpc_controller_node", {}).get("solver_deadline_seconds") is not None else None),
            "started_at_utc": self._started_at.isoformat(),
            "ended_at_utc": (datetime.datetime.now(datetime.timezone.utc).isoformat()
                             if self._recording_status == "finalized" else None),
            "recording_status": self._recording_status,
            "mission_status": "unknown",
            "mpc_rows": self._rows_written,
            "flight_csv_sha256": self._sha256(self.output_path),
            "state_csv_sha256": self._sha256(self._state_file_path),
        }
        path = self.output_path.with_name(self.output_path.stem + "_manifest.json")
        temporary = path.with_name(path.name + ".tmp")
        temporary.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description="Record full MPC flight telemetry including torque & thrust")
    parser.add_argument("--output", "-o", type=Path, default=Path("/tmp/mpc_controller_sim/flight_telemetry.csv"),
                        help="CSV destination file")
    parser.add_argument("--environment", choices=("unknown", "sitl", "hitl", "real"),
                        default="unknown")
    parser.add_argument("--mission", type=Path, help="Mission JSON used by this run")
    parser.add_argument("--config", action="append", type=Path, default=[],
                        help="Configured YAML path; repeat for each file")
    parser.add_argument("--archive-dir", type=Path, help="Archive destination (defaults to repo logs)")
    parser.add_argument("--channel-max-age", type=float, default=0.25,
                        help="Maximum channel source/receive age in seconds")
    args = parser.parse_args()
    if not math.isfinite(args.channel_max_age) or args.channel_max_age <= 0:
        parser.error("--channel-max-age must be positive and finite")

    rclpy.init()
    node = FullFlightTelemetryRecorder(args.output, args.environment, args.mission, args.config, args.archive_dir, args.channel_max_age)

    def stop_recorder(_signal, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_recorder)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
