#!/usr/bin/env python3
"""
Publication-Grade Trajectory Tracking & Control Telemetry Visualizer for MPC Controller.

Generates two comprehensive, publication-quality figures matching benchmark analysis:
  1. <name>_trajectory.png: 6-panel Trajectory Tracking Performance Analysis
     - 3D Flight Corridor Trajectory (Ref & Measured + Ground Shadows + Waypoints)
     - 2D Horizontal Path (XY Projection with Obstacle Avoidance)
     - Altitude Tracking (Z vs Time)
     - Real-time Tracking Errors (XY, |Z|, 3D RMS + 1.0m Pass Gate)
     - Velocity Profile (V_xy Target vs Measured, Climb/Descent V_z + Peak Speed)
     - MPC Solver Execution Time (ms, p95 line, per-run deadline when known)
  2. <name>_torques_thrust.png: 4-panel Control Torques & Thrust Force Telemetry
     - Roll Control Action (Commanded Roll vs Measured Roll / tau_phi)
     - Pitch Control Action (Commanded Pitch vs Measured Pitch / tau_theta)
     - Yaw Control Action (Commanded Yaw vs Measured Yaw / tau_psi)
     - Requested collective specific force and PX4 motor commands

Usage:
  # Auto-detect latest flight log and export to figure/
  python3 scripts/plot_trajectory_tracking.py

  # Specific CSV or ULog file:
  python3 scripts/plot_trajectory_tracking.py logs/flight_speed_sweep_20260921_084517.csv
  # Use performance_dashboard.py for measured-only ULog replay.

  # Options:
  python3 scripts/plot_trajectory_tracking.py --out-dir figure/ --show
"""

import os
import sys
import glob
import json
import math
import argparse
import warnings
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

_SCRIPTS_DIR = Path(__file__).resolve().parent
if str(_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS_DIR))

from telemetry_conventions import (  # noqa: E402
    euler_to_quaternion_rad,
    frd_ned_euler_to_flu_enu,
    frd_ned_to_flu_enu_quaternion,
    quaternion_to_euler_rad,
    unwrap_yaw,
)


def _attitude_euler_from_quaternion_columns(q_columns):
    """Convert a sequence of PX4 FRD/NED quaternions to FLU/ENU Euler angles."""
    return np.asarray(
        [quaternion_to_euler_rad(frd_ned_to_flu_enu_quaternion(q)) for q in q_columns],
        dtype=float,
    )


def _convert_legacy_measured_attitude(df):
    """Convert old recorder Euler columns in memory, without rewriting the CSV."""
    required = ["measured_roll_rad", "measured_pitch_rad", "measured_yaw_rad"]
    if not all(column in df.columns for column in required):
        return df

    marker = df.get("attitude_frame_convention")
    if marker is not None and marker.astype(str).eq("body_flu_to_world_enu").any():
        return df

    warnings.warn(
        "Legacy telemetry has no attitude_frame_convention marker; converting "
        "measured PX4 attitude from FRD/NED to FLU/ENU in memory.",
        RuntimeWarning,
        stacklevel=2,
    )
    converted = np.asarray(
        [
            frd_ned_euler_to_flu_enu((roll, pitch, yaw))
            for roll, pitch, yaw in df[required].to_numpy(dtype=float)
        ],
        dtype=float,
    )
    df = df.copy()
    df[required] = converted
    for axis, index in zip(("roll", "pitch", "yaw"), range(3)):
        df[f"measured_{axis}_deg"] = np.degrees(converted[:, index])
    return df


def _attitude_plot_series(df):
    """Return command/measured attitude series in radians, with yaw unwrapped."""
    zero = np.zeros(len(df), dtype=float)
    command = np.column_stack(
        [df.get(f"control_{axis}_rad", pd.Series(zero, index=df.index)).to_numpy(dtype=float)
         for axis in ("roll", "pitch", "yaw")]
    )
    measured = np.column_stack(
        [df.get(f"measured_{axis}_rad", pd.Series(zero, index=df.index)).to_numpy(dtype=float)
         for axis in ("roll", "pitch", "yaw")]
    )
    command[:, 2] = unwrap_yaw(command[:, 2])
    measured[:, 2] = unwrap_yaw(measured[:, 2], command[:, 2])
    return command, measured


def load_mission_waypoints(mission_json_path):
    """Load waypoint coordinates (x, y, z) from a mission JSON file."""
    if not mission_json_path or not os.path.exists(mission_json_path):
        return {}
    try:
        with open(mission_json_path, 'r', encoding='utf-8') as f:
            data = json.load(f)
        wps = {}
        for item in data.get('mission', {}).get('items', []):
            item_id = item.get('id', '')
            if 'x' in item and 'y' in item and 'z' in item:
                clean_id = item_id.replace('wp_', '').replace('wp', 'WP')
                wps[clean_id] = (float(item['x']), float(item['y']), float(item['z']))
            elif item.get('type') == 'takeoff' and 'z' in item:
                wps['Takeoff'] = (0.0, 0.0, float(item['z']))
        return wps
    except Exception as e:
        sys.stderr.write(f"Warning: Could not parse mission JSON {mission_json_path}: {e}\n")
        return {}


def auto_detect_mission_file(log_path):
    """Use explicit mission metadata; a log filename does not prove provenance."""
    log_dir = Path(log_path).resolve().parent
    report = log_dir / 'validation_report.json'
    if not report.exists():
        return None
    try:
        mission = json.loads(report.read_text(encoding='utf-8')).get('mission_file')
        if mission:
            for candidate in (Path(mission), log_dir / mission,
                              _SCRIPTS_DIR.parent / mission):
                if candidate.is_file():
                    return str(candidate)
    except (OSError, ValueError, TypeError):
        pass
    return None


def find_latest_log():
    """Find the newest telemetry log (CSV or ULog) in workspace or /tmp."""
    candidates = []
    search_dirs = [str(_SCRIPTS_DIR.parent / 'logs'), '/tmp/mpc_controller_sim']
    for d in search_dirs:
        if os.path.exists(d):
            candidates.extend(glob.glob(os.path.join(d, '**/*.csv'), recursive=True))
            candidates.extend(glob.glob(os.path.join(d, '**/*.ulg'), recursive=True))

    valid_candidates = []
    for c in candidates:
        if c.endswith('_state.csv'):
            continue
        sz = os.path.getsize(c)
        if sz > 1000:
            valid_candidates.append((os.path.getmtime(c), c))

    if not valid_candidates:
        return None
    valid_candidates.sort(key=lambda x: x[0], reverse=True)
    return valid_candidates[0][1]


def parse_log(log_path):
    """Parse telemetry from CSV or ULog into a standard pandas DataFrame."""
    if log_path.endswith('.ulg'):
        from pyulog import ULog
        ulog = ULog(log_path)
        pos = ulog.get_dataset('vehicle_local_position').data
        t_pos = pos['timestamp'] * 1e-6
        t0 = t_pos[0]
        t = t_pos - t0

        x = pos['y']
        y = pos['x']
        z = -pos['z']
        vx = pos['vy']
        vy = pos['vx']
        vz = -pos['vz']

        # Position & Velocity setpoints
        sp_x = np.zeros_like(x)
        sp_y = np.zeros_like(y)
        sp_z = np.full_like(z, 10.0)
        sp_vx = np.zeros_like(vx)
        sp_vy = np.zeros_like(vy)
        sp_vz = np.zeros_like(vz)
        try:
            sp = ulog.get_dataset('vehicle_local_position_setpoint').data
            t_sp = sp['timestamp'] * 1e-6 - t0
            sp_x = np.interp(t, t_sp, sp['y'])
            sp_y = np.interp(t, t_sp, sp['x'])
            sp_z = np.interp(t, t_sp, -sp['z'])
            if 'vx' in sp:
                sp_vx = np.interp(t, t_sp, sp['vy'])
                sp_vy = np.interp(t, t_sp, sp['vx'])
                sp_vz = np.interp(t, t_sp, -sp['vz'])
        except Exception:
            pass

        # Torques
        try:
            trq = ulog.get_dataset('vehicle_torque_setpoint').data
            t_trq = trq['timestamp'] * 1e-6 - t0
            tau_phi = np.interp(t, t_trq, trq['xyz[0]'])
            tau_theta = np.interp(t, t_trq, trq['xyz[1]'])
            tau_psi = np.interp(t, t_trq, trq['xyz[2]'])
        except Exception:
            tau_phi = tau_theta = tau_psi = np.zeros_like(t)

        # Thrust
        try:
            th = ulog.get_dataset('vehicle_thrust_setpoint').data
            t_th = th['timestamp'] * 1e-6 - t0
            fz = np.interp(t, t_th, -th['xyz[2]'])
        except Exception:
            fz = np.zeros_like(t)

        # Attitude Measured
        try:
            att = ulog.get_dataset('vehicle_attitude').data
            t_att = att['timestamp'] * 1e-6 - t0
            q_columns = np.column_stack([att[f'q[{i}]'] for i in range(4)])
            euler_flu_enu = _attitude_euler_from_quaternion_columns(q_columns)
            euler_flu_enu[:, 2] = unwrap_yaw(euler_flu_enu[:, 2])
            meas_roll = np.interp(t, t_att, euler_flu_enu[:, 0])
            meas_pitch = np.interp(t, t_att, euler_flu_enu[:, 1])
            meas_yaw = np.interp(t, t_att, euler_flu_enu[:, 2])
        except Exception:
            meas_roll = meas_pitch = meas_yaw = np.zeros_like(t)

        # Attitude Commanded
        ctrl_roll = np.zeros_like(t)
        ctrl_pitch = np.zeros_like(t)
        ctrl_yaw = np.zeros_like(t)
        try:
            att_sp = ulog.get_dataset('vehicle_attitude_setpoint').data
            t_att_sp = att_sp['timestamp'] * 1e-6 - t0
            q_columns = np.column_stack([att_sp[f'q_d[{i}]'] for i in range(4)])
            euler_flu_enu = _attitude_euler_from_quaternion_columns(q_columns)
            euler_flu_enu[:, 2] = unwrap_yaw(euler_flu_enu[:, 2])
            ctrl_roll = np.interp(t, t_att_sp, euler_flu_enu[:, 0])
            ctrl_pitch = np.interp(t, t_att_sp, euler_flu_enu[:, 1])
            ctrl_yaw = np.interp(t, t_att_sp, euler_flu_enu[:, 2])
        except Exception:
            pass

        # Motors
        motor_max = np.zeros_like(t)
        try:
            mot = ulog.get_dataset('actuator_motors').data
            t_mot = mot['timestamp'] * 1e-6 - t0
            all_m = np.column_stack([mot[f'control[{i}]'] for i in range(4) if f'control[{i}]' in mot])
            max_m = np.max(all_m, axis=1)
            motor_max = np.interp(t, t_mot, max_m)
        except Exception:
            pass

        return pd.DataFrame({
            'timestamp_seconds': t,
            'measured_x': x,
            'measured_y': y,
            'measured_z': z,
            'reference_x': sp_x,
            'reference_y': sp_y,
            'reference_z': sp_z,
            'measured_vx_m_s': vx,
            'measured_vy_m_s': vy,
            'measured_vz_m_s': vz,
            'reference_vx_m_s': sp_vx,
            'reference_vy_m_s': sp_vy,
            'reference_vz_m_s': sp_vz,
            'tau_phi': tau_phi,
            'tau_theta': tau_theta,
            'tau_psi': tau_psi,
            'fz': fz,
            'control_roll_rad': ctrl_roll,
            'control_pitch_rad': ctrl_pitch,
            'control_yaw_rad': ctrl_yaw,
            'measured_roll_rad': meas_roll,
            'measured_pitch_rad': meas_pitch,
            'measured_yaw_rad': meas_yaw,
            'motor_max_normalized': motor_max,
        })

    else:
        df = pd.read_csv(log_path)
        # New recorder CSVs are already FLU/ENU. Older CSVs contain raw PX4
        # FRD/NED Euler values, so convert them only in memory for plotting.
        df = _convert_legacy_measured_attitude(df)
        manifest_path = Path(log_path).with_name(Path(log_path).stem + '_manifest.json')
        if manifest_path.is_file():
            df.attrs['manifest'] = json.loads(manifest_path.read_text(encoding='utf-8'))

        if 'motor_max_normalized' not in df.columns and 'motor_1' in df.columns:
            m_cols = [c for c in ['motor_1', 'motor_2', 'motor_3', 'motor_4'] if c in df.columns]
            if m_cols:
                df['motor_max_normalized'] = df[m_cols].max(axis=1)

        if 'control_roll_rad' not in df.columns and 'desired_roll_deg' in df.columns:
            df['control_roll_rad'] = np.radians(df['desired_roll_deg'])
            df['control_pitch_rad'] = np.radians(df['desired_pitch_deg'])
            df['control_yaw_rad'] = np.radians(df['desired_yaw_deg'])

        if 'measured_roll_rad' not in df.columns and 'measured_roll_deg' in df.columns:
            df['measured_roll_rad'] = np.radians(df['measured_roll_deg'])
            df['measured_pitch_rad'] = np.radians(df['measured_pitch_deg'])
            df['measured_yaw_rad'] = np.radians(df['measured_yaw_deg'])

        return df


# -------------------------------------------------------------
# PLOT 1: TRAJECTORY TRACKING PERFORMANCE (6 PANELS)
# -------------------------------------------------------------
def plot_trajectory_tracking(df, out_png, title, waypoints=None, show=False):
    t = df['timestamp_seconds'] - df['timestamp_seconds'].iloc[0]

    # Only compare measurements with a reference sampled at the PX4 source time.
    alignment = df.get('reference_alignment', pd.Series(False, index=df.index))
    valid = alignment.eq('source_sample')
    err_xy = np.sqrt((df['measured_x'] - df['reference_x'])**2 +
                     (df['measured_y'] - df['reference_y'])**2).where(valid)
    err_z = np.abs(df['measured_z'] - df['reference_z']).where(valid)
    err_3d = np.sqrt(err_xy**2 + err_z**2)

    mean_err_xy = err_xy.mean()
    max_err_xy = err_xy.max()
    max_z_err = err_z.max()
    rms_3d = np.sqrt((err_3d**2).mean())
    metric_text = lambda value: f'{value:.2f}' if np.isfinite(value) else 'N/A'

    plt.style.use('seaborn-v0_8-whitegrid' if 'seaborn-v0_8-whitegrid' in plt.style.available else 'default')
    fig = plt.figure(figsize=(20, 13), facecolor='#FAFAFB')
    fig.suptitle(f'{title} - Trajectory Tracking Performance Analysis',
                 fontsize=18, fontweight='bold', color='#1D3557', y=0.98)

    c_ref = '#E11D48'       # Vibrant Crimson Red
    c_meas = '#0284C7'      # Rich Ocean Blue
    c_shadow_ref = '#FDA4AF'
    c_shadow_meas = '#94A3B8'
    c_err = '#D97706'       # Amber
    c_z = '#0D9488'         # Teal
    c_alert = '#DC2626'     # Alert Red

    # --- Subplot 1: 3D Flight Corridor Trajectory ---
    ax1 = fig.add_subplot(2, 3, 1, projection='3d')
    ax1.set_facecolor('#F8FAFC')

    z_min = min(df['measured_z'].min(), df['reference_z'].min()) - 0.5

    # Ground shadows
    ax1.plot(df['reference_x'], df['reference_y'], np.full_like(df['reference_z'], z_min),
             color=c_shadow_ref, linestyle='--', linewidth=1.2, alpha=0.7, label='Reference Ground Shadow')
    ax1.plot(df['measured_x'], df['measured_y'], np.full_like(df['measured_z'], z_min),
             color=c_shadow_meas, linestyle='-', linewidth=1.0, alpha=0.6, label='MPC Response Ground Shadow')

    # Reference Trajectory (Bold dashed)
    ax1.plot(df['reference_x'], df['reference_y'], df['reference_z'],
             color=c_ref, linestyle='--', linewidth=2.5, label='Reference Trajectory (Target)', alpha=0.95, zorder=5)

    # MPC Response Trajectory (Solid)
    ax1.plot(df['measured_x'], df['measured_y'], df['measured_z'],
             color=c_meas, linestyle='-', linewidth=1.8, label='MPC Response (Actual Flight)', alpha=0.9, zorder=6)

    # Waypoints
    if waypoints:
        for wp_id, (wx, wy, wz) in waypoints.items():
            ax1.scatter(wx, wy, wz, color='#F59E0B', s=50, marker='D', edgecolors='#78350F', linewidth=1.2, zorder=10)
            ax1.text(wx, wy, wz + 0.4, f' {wp_id}', fontsize=7.5, fontweight='bold', color='#1E293B')

    # Start and End markers
    ax1.scatter(df['reference_x'].iloc[0], df['reference_y'].iloc[0], df['reference_z'].iloc[0],
                color='#10B981', s=100, marker='o', edgecolors='white', linewidth=1.8, label='Start / Takeoff', zorder=12)
    ax1.scatter(df['reference_x'].iloc[-1], df['reference_y'].iloc[-1], df['reference_z'].iloc[-1],
                color='#EF4444', s=110, marker='X', edgecolors='white', linewidth=1.8, label='End / Land', zorder=12)

    ax1.set_title('3D Flight Corridor Trajectory', fontsize=12, fontweight='bold', pad=10, color='#1E293B')
    ax1.set_xlabel('X [m]', fontsize=10, fontweight='semibold')
    ax1.set_ylabel('Y [m]', fontsize=10, fontweight='semibold')
    ax1.set_zlabel('Z [m]', fontsize=10, fontweight='semibold')
    ax1.legend(loc='upper right', frameon=True, facecolor='white', framealpha=0.92, fontsize=7.5)
    ax1.view_init(elev=28, azim=42)

    # --- Subplot 2: 2D Horizontal Path (XY Projection) ---
    ax2 = fig.add_subplot(2, 3, 2)
    ax2.set_facecolor('#FFFFFF')
    ax2.plot(df['reference_x'], df['reference_y'], color=c_ref, linestyle='--', linewidth=2.4, label='Reference Path')
    ax2.plot(df['measured_x'], df['measured_y'], color=c_meas, linestyle='-', linewidth=1.6, label='MPC Flight Path')
    if waypoints:
        for wp_id, (wx, wy, wz) in waypoints.items():
            ax2.scatter(wx, wy, color='#F59E0B', s=45, marker='D', edgecolors='#78350F', zorder=8)
            ax2.text(wx, wy + 0.6, f' {wp_id}', fontsize=7.5, fontweight='bold', color='#1E293B')
    ax2.scatter(df['reference_x'].iloc[0], df['reference_y'].iloc[0], color='#10B981', s=90, marker='o', zorder=10, label='Start')
    ax2.scatter(df['reference_x'].iloc[-1], df['reference_y'].iloc[-1], color='#EF4444', s=100, marker='X', zorder=10, label='End')
    ax2.set_title('2D Horizontal Path (XY Projection)', fontsize=12, fontweight='bold', color='#1E293B')
    ax2.set_xlabel('X [m]', fontsize=10, fontweight='semibold')
    ax2.set_ylabel('Y [m]', fontsize=10, fontweight='semibold')
    ax2.axis('equal')
    ax2.grid(True, linestyle=':', alpha=0.6)
    ax2.legend(loc='best', frameon=True, facecolor='white', framealpha=0.9, fontsize=8.5)

    # --- Subplot 3: Altitude Tracking (Z vs Time) ---
    ax3 = fig.add_subplot(2, 3, 3)
    ax3.set_facecolor('#FFFFFF')
    ax3.plot(t, df['reference_z'], color=c_ref, linestyle='--', linewidth=2.2, label='Reference Z (Target)')
    ax3.plot(t, df['measured_z'], color=c_meas, linestyle='-', linewidth=1.5, label='Measured Z (MPC Response)')
    ax3.set_title('Altitude Tracking (Z vs Time)', fontsize=12, fontweight='bold', color='#1E293B')
    ax3.set_xlabel('Elapsed Time [s]', fontsize=10, fontweight='semibold')
    ax3.set_ylabel('Altitude Z [m]', fontsize=10, fontweight='semibold')
    ax3.grid(True, linestyle=':', alpha=0.6)
    ax3.legend(loc='best', frameon=True, facecolor='white', framealpha=0.9, fontsize=9)

    # --- Subplot 4: Real-time Tracking Errors ---
    ax4 = fig.add_subplot(2, 3, 4)
    ax4.set_facecolor('#FFFFFF')
    ax4.plot(t, err_xy, color=c_err, linewidth=1.3, label=f'XY Error (Mean: {metric_text(mean_err_xy)}m, Max: {metric_text(max_err_xy)}m)')
    ax4.plot(t, err_z, color=c_z, linewidth=1.2, label=f'|Z Error| (Max: {metric_text(max_z_err)}m)')
    ax4.plot(t, err_3d, color='#6B7280', linestyle=':', linewidth=1.0, label=f'3D Error (RMS: {metric_text(rms_3d)}m)')
    ax4.axhline(y=1.0, color=c_alert, linestyle='--', linewidth=1.2, label='Error reference (1.0 m)')
    ax4.set_title('Source-aligned Tracking Errors', fontsize=12, fontweight='bold', color='#1E293B')
    ax4.set_xlabel('Elapsed Time [s]', fontsize=10, fontweight='semibold')
    ax4.set_ylabel('Tracking Error [m]', fontsize=10, fontweight='semibold')
    ax4.grid(True, linestyle=':', alpha=0.6)
    ax4.legend(loc='upper right', frameon=True, facecolor='white', framealpha=0.9, fontsize=8)

    # --- Subplot 5: Velocity Profile ---
    ax5 = fig.add_subplot(2, 3, 5)
    ax5.set_facecolor('#FFFFFF')
    if 'measured_vx_m_s' in df.columns and 'reference_vx_m_s' in df.columns:
        v_meas = np.sqrt(df['measured_vx_m_s']**2 + df['measured_vy_m_s']**2)
        v_ref = np.sqrt(df['reference_vx_m_s']**2 + df['reference_vy_m_s']**2)
        ax5.plot(t, v_ref, color=c_ref, linestyle='--', linewidth=2.0, label='Target Speed (xy)')
        ax5.plot(t, v_meas, color=c_meas, linewidth=1.4, label='Measured Speed (xy)')
        if 'measured_vz_m_s' in df.columns:
            ax5.plot(t, df['measured_vz_m_s'], color='#6366F1', linewidth=1.0, alpha=0.6, label='Climb/Descent (z)')
        max_speed = v_meas.max()
        ax5.set_title(f'Velocity Profile (Peak: {max_speed:.1f} m/s)', fontsize=12, fontweight='bold', color='#1E293B')
    else:
        ax5.set_title('Velocity Profile', fontsize=12, fontweight='bold', color='#1E293B')
    ax5.set_xlabel('Elapsed Time [s]', fontsize=10, fontweight='semibold')
    ax5.set_ylabel('Velocity [m/s]', fontsize=10, fontweight='semibold')
    ax5.grid(True, linestyle=':', alpha=0.6)
    ax5.legend(loc='best', frameon=True, facecolor='white', framealpha=0.9, fontsize=8.5)

    # --- Subplot 6: MPC Solver Execution Time ---
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.set_facecolor('#FFFFFF')
    if 'solve_time_ms' in df.columns and not df['solve_time_ms'].isna().all():
        ax6.plot(t, df['solve_time_ms'], color='#8B5CF6', linewidth=1.1, label='Solve Time (ms)')
        p95 = df['solve_time_ms'].quantile(0.95)
        ax6.axhline(y=p95, color='#F59E0B', linestyle=':', linewidth=1.3, label=f'p95 ({p95:.2f} ms)')
        deadline = df.attrs.get('manifest', {}).get('configured_solver_deadline_ms')
        if deadline is not None:
            ax6.axhline(y=deadline, color=c_alert, linestyle='--', linewidth=1.3,
                        label=f'Configured deadline ({deadline:g} ms)')
        ax6.set_title('MPC Solver Execution Time', fontsize=12, fontweight='bold', color='#1E293B')
        ax6.set_ylabel('Duration [ms]', fontsize=10, fontweight='semibold')
        ax6.set_ylim(0, max((deadline or 0) * 1.2, df['solve_time_ms'].max() * 1.15))
        ax6.legend(loc='upper right', frameon=True, facecolor='white', framealpha=0.9, fontsize=8)
    else:
        if 'measured_roll_rad' in df.columns:
            ax6.plot(t, np.degrees(df['measured_roll_rad']), color='#2563EB', linewidth=1.2, label='Roll (deg)')
            ax6.plot(t, np.degrees(df['measured_pitch_rad']), color='#16A34A', linewidth=1.2, label='Pitch (deg)')
            ax6.set_title('Attitude Angles vs Time', fontsize=12, fontweight='bold', color='#1E293B')
            ax6.set_ylabel('Angle [deg]', fontsize=10, fontweight='semibold')
            ax6.legend(loc='upper right', fontsize=8.5)
    ax6.set_xlabel('Elapsed Time [s]', fontsize=10, fontweight='semibold')
    ax6.grid(True, linestyle=':', alpha=0.6)

    plt.tight_layout(rect=[0, 0.03, 1, 0.96])
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    plt.savefig(out_png, dpi=200)
    print(f'Saved Trajectory Figure: {out_png}')
    if show:
        plt.show()
    plt.close()


# -------------------------------------------------------------
# PLOT 2: CONTROL TORQUES & THRUST (4 PANELS)
# -------------------------------------------------------------
# PLOT 2: ATTITUDE RESPONSE (3 PANELS)
# -------------------------------------------------------------
def plot_attitude_response(df, out_png, title, show=False):
    """Plot desired/measured attitude in body-FLU/world-ENU coordinates."""
    t = df['timestamp_seconds'].to_numpy(dtype=float)
    t = t - t[0]
    command, measured = _attitude_plot_series(df)
    labels = ('Roll', 'Pitch', 'Yaw')
    colors = ('#2563EB', '#16A34A', '#9333EA')
    plt.style.use('seaborn-v0_8-whitegrid' if 'seaborn-v0_8-whitegrid' in plt.style.available else 'default')
    fig, axes = plt.subplots(3, 1, figsize=(16, 11), sharex=True, facecolor='#FAFAFB')
    fig.suptitle(f'{title} - Attitude Response (body FLU / world ENU)',
                 fontsize=17, fontweight='bold', color='#1D3557', y=0.98)
    for index, (axis, label, color) in enumerate(zip(axes, labels, colors)):
        axis.plot(t, np.degrees(command[:, index]), '--', color='#DC2626', linewidth=1.5,
                  label=f'Commanded {label}')
        axis.plot(t, np.degrees(measured[:, index]), '-', color=color, linewidth=1.2,
                  label=f'Measured {label}')
        axis.set_ylabel(f'{label} [deg]')
        axis.set_title(f'{label} attitude response — FLU/ENU', fontsize=11, fontweight='bold')
        axis.grid(True, linestyle=':', alpha=0.6)
        axis.legend(loc='best', fontsize=9)
    axes[-1].set_xlabel('Elapsed Time [s]')
    plt.tight_layout(rect=[0, 0.03, 1, 0.96])
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    plt.savefig(out_png, dpi=200)
    print(f'Saved Attitude Response Figure: {out_png}')
    if show:
        plt.show()
    plt.close()


# -------------------------------------------------------------
# PLOT 3: PX4 TORQUES & THRUST (4 PANELS)
# -------------------------------------------------------------
def plot_torques_thrust(df, out_png, title, show=False):
    t = df['timestamp_seconds'] - df['timestamp_seconds'].iloc[0]

    plt.style.use('seaborn-v0_8-whitegrid' if 'seaborn-v0_8-whitegrid' in plt.style.available else 'default')
    fig, axes = plt.subplots(2, 2, figsize=(16, 10), facecolor='#FAFAFB')
    fig.suptitle(f'{title} - Control Torques & Thrust Force Telemetry',
                 fontsize=17, fontweight='bold', color='#1D3557', y=0.98)

    # Subplot (0,0): actual PX4 roll torque; attitude is plotted separately.
    ax0 = axes[0, 0]
    if 'tau_phi' in df.columns:
        ax0.plot(t, df['tau_phi'], color='#2563EB', linewidth=1.3, label=r'$\tau_\phi$ Setpoint')
    ax0.set_ylabel(r'Roll Torque $\tau_\phi$ [norm]', fontsize=10, fontweight='semibold')
    ax0.set_title(r'PX4 Roll Torque ($\tau_\phi$) — body-FRD', fontsize=12, fontweight='bold', color='#1E293B')
    ax0.set_xlabel('Elapsed Time [s]', fontsize=10)
    ax0.grid(True, linestyle=':', alpha=0.6)
    ax0.legend(loc='best', fontsize=9)

    # Subplot (0,1): actual PX4 pitch torque.
    ax1 = axes[0, 1]
    if 'tau_theta' in df.columns:
        ax1.plot(t, df['tau_theta'], color='#16A34A', linewidth=1.3, label=r'$\tau_\theta$ Setpoint')
    ax1.set_ylabel(r'Pitch Torque $\tau_\theta$ [norm]', fontsize=10, fontweight='semibold')
    ax1.set_title(r'PX4 Pitch Torque ($\tau_\theta$) — body-FRD', fontsize=12, fontweight='bold', color='#1E293B')
    ax1.set_xlabel('Elapsed Time [s]', fontsize=10)
    ax1.grid(True, linestyle=':', alpha=0.6)
    ax1.legend(loc='best', fontsize=9)

    # Subplot (1,0): actual PX4 yaw torque.
    ax2 = axes[1, 0]
    if 'tau_psi' in df.columns:
        ax2.plot(t, df['tau_psi'], color='#9333EA', linewidth=1.3, label=r'$\tau_\psi$ Setpoint')
    ax2.set_ylabel(r'Yaw Torque $\tau_\psi$ [norm]', fontsize=10, fontweight='semibold')
    ax2.set_title(r'PX4 Yaw Torque ($\tau_\psi$) — body-FRD', fontsize=12, fontweight='bold', color='#1E293B')
    ax2.set_xlabel('Elapsed Time [s]', fontsize=10)
    ax2.grid(True, linestyle=':', alpha=0.6)
    ax2.legend(loc='best', fontsize=9)

    # Subplot (1,1): Thrust Force / Collective Actuation
    ax3 = axes[1, 1]
    if 'desired_collective_specific_force_m_s2' in df.columns and not df['desired_collective_specific_force_m_s2'].isna().all():
        ax3.plot(t, df['desired_collective_specific_force_m_s2'], color='#DC2626', linewidth=1.4, label='Requested Collective (m/s²)')
        ax3.axhline(y=9.80665, color='#6B7280', linestyle='--', label='Gravity Hover (9.81 m/s²)')
        ax3.set_ylabel('Specific Force $a_{coll}$ [m/s²]', fontsize=10, fontweight='semibold', color='#DC2626')
    # elif 'fz' in df.columns and not (df['fz'] == 0).all():
    #     ax3.plot(t, df['fz'], color='#DC2626', linewidth=1.4, label='Normalized Thrust $f_z$')
    #     ax3.set_ylabel('Normalized Thrust $f_z$', fontsize=10, fontweight='semibold', color='#DC2626')

    # if 'motor_max_normalized' in df.columns and not df['motor_max_normalized'].isna().all() and (df['motor_max_normalized'] > 0).any():
    #     ax3_twin = ax3.twinx()
    #     ax3_twin.plot(t, df['motor_max_normalized'], color='#0284C7', linestyle=':', linewidth=1.2, label='Motor Max Output', alpha=0.7)
    #     ax3_twin.set_ylabel('Motor Output [0-1]', color='#0284C7')
    #     ax3_twin.legend(loc='lower right', fontsize=8.5)

    ax3.set_title(r'Requested Collective (not measured thrust)', fontsize=12, fontweight='bold', color='#1E293B')
    ax3.set_xlabel('Elapsed Time [s]', fontsize=10)
    ax3.grid(True, linestyle=':', alpha=0.6)
    ax3.legend(loc='upper right', fontsize=8.5)

    plt.tight_layout(rect=[0, 0.03, 1, 0.96])
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    plt.savefig(out_png, dpi=200)
    print(f'Saved Torques & Thrust Figure: {out_png}')
    if show:
        plt.show()
    plt.close()


def determine_figure_title(log_path, custom_name=None):
    """Determine clean publication title based on file path and folder context."""
    if custom_name:
        return custom_name.replace('_', ' ').title(), custom_name

    p = Path(log_path).resolve()
    stem = p.stem
    parent = p.parent.name
    grandparent = p.parent.parent.name if p.parent.parent else ''

    # Handle standard benchmark directories (e.g. obstacle_slalom/run_07_cpu_stress/tpmc_metrics.csv)
    if 'slalom' in grandparent.lower() or 'canyon' in grandparent.lower() or 'square' in grandparent.lower():
        clean_mission = grandparent.replace('_', ' ').title()
        clean_run = parent.replace('_', ' ').upper() if 'cpu' in parent.lower() else parent.replace('_', ' ').title()
        title = f"{clean_mission} ({clean_run})"
        base_name = f"{grandparent}_{parent}"
        return title, base_name

    if 'run_' in parent.lower():
        clean_parent = parent.replace('_', ' ').title()
        title = f"{clean_parent}"
        base_name = f"{parent}_{stem}"
        return title, base_name

    title = stem.replace('_', ' ').title()
    return title, stem


def main():
    parser = argparse.ArgumentParser(description="Publication-Grade MPC Flight Plots Exporter")
    parser.add_argument("log_path", nargs="?", default=None, help="Path to telemetry CSV or ULog file (default: auto-detect latest)")
    parser.add_argument("--out-dir", "-o", default="figure", help="Destination directory for figures (default: figure/)")
    parser.add_argument("--mission", "-m", default=None, help="Path to mission JSON file for waypoint landmarks")
    parser.add_argument("--name", "-n", default=None, help="Custom base name / title for exported figures")
    parser.add_argument("--show", "-s", action="store_true", help="Display figures interactively")
    args = parser.parse_args()

    log_file = args.log_path
    if not log_file:
        print("No log file specified. Auto-detecting newest flight telemetry...")
        log_file = find_latest_log()
        if not log_file:
            sys.stderr.write("Error: No telemetry logs found in workspace or /tmp.\n")
            sys.exit(1)
        print(f"Detected newest log: {log_file}")

    if not os.path.exists(log_file):
        sys.stderr.write(f"Error: Log file not found: {log_file}\n")
        sys.exit(1)
    if Path(log_file).suffix.lower() == '.ulg':
        parser.exit(1, "ULog has no mission-aligned reference in this script; use performance_dashboard.py for measured-only replay.\n")

    # Mission waypoints
    mission_file = args.mission or auto_detect_mission_file(log_file)
    if mission_file:
        print(f"Using mission configuration: {mission_file}")
    waypoints = load_mission_waypoints(mission_file)

    title, base_name = determine_figure_title(log_file, args.name)

    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)
    traj_png = os.path.join(out_dir, f"{base_name}_trajectory.png")
    att_png = os.path.join(out_dir, f"{base_name}_attitude_response.png")
    trq_png = os.path.join(out_dir, f"{base_name}_torques_thrust.png")

    print(f"Parsing log: {log_file} ...")
    try:
        df = parse_log(log_file)
        required = {'timestamp_seconds', 'measured_x', 'measured_y', 'measured_z',
                    'reference_x', 'reference_y', 'reference_z'}
        missing = required.difference(df.columns)
        if df.empty or missing:
            raise ValueError(f"Empty telemetry or missing columns: {sorted(missing)}")
    except (OSError, ValueError, ImportError) as error:
        parser.exit(1, f"Error: {error}\n")
    print(f"Loaded {len(df)} telemetry samples.")

    print(f"Rendering Trajectory Tracking Analysis (6 panels)...")
    plot_trajectory_tracking(df, traj_png, title, waypoints, show=args.show)

    print(f"Rendering Attitude Response (3 panels)...")
    plot_attitude_response(df, att_png, title, show=args.show)

    print(f"Rendering PX4 Torques & Thrust Telemetry (4 panels)...")
    plot_torques_thrust(df, trq_png, title, show=args.show)

    print(f"\nSuccessfully generated publication-grade flight figures:")
    print(f"  1. {traj_png}")
    print(f"  2. {att_png}")
    print(f"  3. {trq_png}")


if __name__ == "__main__":
    main()
