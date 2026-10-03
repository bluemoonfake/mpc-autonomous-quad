"""Exercise the compiled MPC node with clock jumps without changing the host clock."""

import os
import random
import subprocess
import time

import pytest
import rclpy
from builtin_interfaces.msg import Time
from mpc_controller.msg import (
    MpcTranslationalOutput,
    ReferenceTrajectory,
    TrajectoryPoint,
    VehicleState,
)
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class MpcTimingHarness:
    def __init__(self, log_file):
        domain_id = random.randrange(140, 200)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain_id)
        self.node = Node("mpc_timing_test", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.origin = time.monotonic()
        self.ros_offset = 100.0
        self.frozen_ros_time = None
        self.outputs = []
        self.clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self.state_pub = self.node.create_publisher(VehicleState, "/timing/vehicle_state", 10)
        self.reference_pub = self.node.create_publisher(
            ReferenceTrajectory, "/timing/reference_trajectory", 10
        )
        self.output_sub = self.node.create_subscription(
            MpcTranslationalOutput, "/timing/mpc_translational_output", self.outputs.append, 10
        )
        self.process = subprocess.Popen(
            [
                os.environ["MPC_CONTROLLER_NODE"],
                "--ros-args", "-r", "__ns:=/timing",
                "-p", "use_sim_time:=true",
                "-p", "max_tilt:=0.7",
            ],
            env={**os.environ, "ROS_DOMAIN_ID": str(domain_id)},
            stdout=log_file,
            stderr=subprocess.STDOUT,
        )

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=5)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def ros_time(self):
        if self.frozen_ros_time is not None:
            return self.frozen_ros_time
        return self.ros_offset + time.monotonic() - self.origin

    def stamp(self, offset_seconds=0.0):
        nanoseconds = int((self.ros_time() + offset_seconds) * 1_000_000_000)
        return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)

    def publish_state(self):
        state = VehicleState()
        state.header.stamp = self.stamp()
        state.header.frame_id = "map"
        state.position = [0.0, 0.0, 1.0]
        state.attitude = [1.0, 0.0, 0.0, 0.0]
        state.valid = state.position_valid = state.velocity_valid = True
        state.acceleration_valid = state.attitude_valid = True
        self.state_pub.publish(state)

    def publish_reference(self):
        reference = ReferenceTrajectory()
        # /clock is delivered asynchronously; do not create a reference in its future.
        reference.header.stamp = self.stamp(-0.05)
        reference.header.frame_id = "map"
        reference.trajectory_id = 1
        reference.hold_after_end = True
        point = TrajectoryPoint()
        point.position = [0.0, 0.0, 1.0]
        reference.points = [point]
        self.reference_pub.publish(reference)

    def pump(self, duration, *, state=False, reference=False):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert self.process.poll() is None, "MPC node exited unexpectedly"
            self.clock_pub.publish(Clock(clock=self.stamp()))
            if state:
                self.publish_state()
            if reference:
                self.publish_reference()
            self.executor.spin_once(timeout_sec=0.005)
            time.sleep(0.005)


@pytest.fixture
def mpc(tmp_path):
    log_path = tmp_path / "mpc.log"
    with log_path.open("w") as log_file:
        harness = MpcTimingHarness(log_file)
        try:
            deadline = time.monotonic() + 8.0
            while not (
                harness.state_pub.get_subscription_count()
                and harness.reference_pub.get_subscription_count()
                and harness.clock_pub.get_subscription_count()
            ):
                assert time.monotonic() < deadline, "MPC subscriptions were not discovered"
                harness.pump(0.05)
            harness.pump(0.15)
            harness.pump(0.2, state=True, reference=True)
            assert harness.outputs, log_path.read_text()
            yield harness
        finally:
            harness.close()


@pytest.mark.parametrize("jump_seconds", [-2.0, 2.0])
@pytest.mark.parametrize("first_stream", ["state", "reference"])
def test_clock_jump_requires_both_new_inputs(mpc, jump_seconds, first_stream):
    mpc.ros_offset += jump_seconds
    # Allow detection and delivery of any output already queued before the jump.
    mpc.pump(0.1)
    mpc.outputs.clear()
    mpc.pump(0.1)
    assert not mpc.outputs

    mpc.pump(0.1, **{first_stream: True})
    assert not mpc.outputs, "MPC used an input cached before the clock jump"
    mpc.pump(0.2, state=True, reference=True)
    assert mpc.outputs, "MPC did not accept fresh inputs in the new time epoch"


def test_state_timeout_uses_real_time_when_ros_clock_is_frozen(mpc):
    mpc.frozen_ros_time = mpc.ros_time()
    mpc.pump(0.35, reference=True)
    mpc.outputs.clear()
    mpc.pump(0.1, reference=True)
    assert not mpc.outputs, "MPC kept solving with state older than 0.25 real seconds"
    mpc.pump(0.2, state=True, reference=True)
    assert mpc.outputs


def test_reference_timeout_uses_real_time_when_ros_clock_is_frozen(mpc):
    mpc.frozen_ros_time = mpc.ros_time()
    mpc.pump(1.6, state=True)
    mpc.outputs.clear()
    mpc.pump(0.1, state=True)
    assert not mpc.outputs, "MPC kept solving with reference older than 1.5 real seconds"
    mpc.pump(0.2, state=True, reference=True)
    assert mpc.outputs
