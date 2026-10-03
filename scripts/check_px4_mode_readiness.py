#!/usr/bin/env python3
"""Bound startup on actual PX4 DDS replies and registered external modes."""

import argparse
from pathlib import Path
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse, VehicleStatus


def check_readiness(phase, timeout_seconds, ros_log):
    node = rclpy.create_node("px4_mode_startup_check")
    sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    state = {"reply": False, "status": None, "received": 0.0}
    requested_topic = "/fmu/out/vehicle_status"

    def receive_format(msg):
        name = bytes(msg.topic_name).split(b"\0", 1)[0].decode("ascii", errors="replace")
        if (name == requested_topic and
                msg.protocol_version == MessageFormatRequest.LATEST_PROTOCOL_VERSION and msg.success):
            state["reply"] = True

    def receive_status(msg):
        state["status"] = msg
        state["received"] = time.monotonic()

    node.create_subscription(MessageFormatResponse, "/fmu/out/message_format_response",
                             receive_format, sensor_qos)
    node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1",
                             receive_status, sensor_qos)
    publisher = node.create_publisher(MessageFormatRequest, "/fmu/in/message_format_request", 1)
    request = MessageFormatRequest()
    request.protocol_version = MessageFormatRequest.LATEST_PROTOCOL_VERSION
    encoded = requested_topic.encode("ascii")
    request.topic_name = list(encoded) + [0] * (50 - len(encoded))
    deadline = time.monotonic() + timeout_seconds
    next_request = 0.0
    stable_since = None
    required_nodes = {"px4_attitude_mode_node", "pid_mode_node"}
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if phase == "transport" and now >= next_request:
                publisher.publish(request)
                next_request = now + 0.3
            rclpy.spin_once(node, timeout_sec=0.1)
            status = state["status"]
            recent_status = status is not None and time.monotonic() - state["received"] < 1.0
            if phase == "transport":
                if state["reply"] and recent_status:
                    print("PX4 DDS ready: fresh VehicleStatus and successful message-format reply")
                    return True
            elif recent_status:
                nodes = {name for name, _namespace in node.get_node_names_and_namespaces()}
                log = ros_log.read_text(errors="replace") if ros_log.is_file() else ""
                registered = all(message in log for message in (
                    "MPC Controller registered with PX4: mode_id=",
                    "PX4 PID registered with PX4: mode_id=",
                ))
                ready = required_nodes.issubset(nodes) and registered
                if ready:
                    stable_since = stable_since or time.monotonic()
                    if time.monotonic() - stable_since >= 2.0:
                        print("External modes ready: MPC/PID registration succeeded and both nodes remain alive")
                        return True
                else:
                    stable_since = None
        print(f"PX4 {phase} readiness timed out after {timeout_seconds:g} s; inspect ros.log and px4.log")
        return False
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("transport", "modes"), required=True)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--ros-log", type=Path, default=Path("/tmp/mpc_controller_sim/ros.log"))
    args = parser.parse_args()
    rclpy.init()
    try:
        success = check_readiness(args.phase, args.timeout, args.ros_log)
    finally:
        rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
