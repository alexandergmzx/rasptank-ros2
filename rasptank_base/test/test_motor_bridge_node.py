"""motor_bridge node tests on the recording mock — the shutdown guarantees.

Two layers:
  * in-process (rclpy, no spin): callback wiring, watchdog, and the
    exception/finally path, with the mock injected;
  * one subprocess test: the REAL process gets SIGTERM mid-motion and the
    journal on disk must show the motors were zeroed before it died. This is
    the closest x86 can get to yanking the plug; SIGKILL remains the
    deadman's problem by design.

Domains are isolated so a stray fleet session can't feed these tests, and
FastDDS is pinned to UDP (OI-13: accumulated shm segments blind new
participants).
"""
import json
import os
import signal
import subprocess
import sys
import time

import pytest

os.environ.setdefault('ROS_DOMAIN_ID', '73')
os.environ.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.duration import Duration  # noqa: E402

from rasptank_base.motor_bridge_node import MotorBridge  # noqa: E402
from rasptank_base.motor_hw import RecordingMotorOutputs  # noqa: E402

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    hw = RecordingMotorOutputs()
    n = MotorBridge(hw=hw)
    yield n, hw
    n.destroy_node()


def twist(vx=0.0, vy=0.0, wz=0.0):
    t = Twist()
    t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
    return t


def test_cmd_reaches_hardware(node):
    n, hw = node
    n._on_cmd(twist(vx=0.2))
    assert hw.last_set is not None
    left, right = hw.last_set
    assert left > 0 and right > 0


def test_zero_cmd_zeroes_tracks(node):
    n, hw = node
    n._on_cmd(twist(vx=0.2))
    n._on_cmd(twist())
    assert hw.last_set == (0.0, 0.0)


def test_shutdown_after_motion_leaves_motors_stopped(node):
    # The finally-block path: whatever was commanded, shutdown_hw ends at zero.
    n, hw = node
    n._on_cmd(twist(vx=0.3, wz=0.5))
    assert not hw.final_is_stopped
    n.shutdown_hw()
    assert hw.final_is_stopped and hw.closed


def test_shutdown_survives_a_raising_backend(ros):
    # An H-bridge whose stop() raises must not stop close() from running,
    # and shutdown_hw must never propagate — it runs inside finally.
    class Grumpy(RecordingMotorOutputs):
        def stop(self):
            super().stop()
            raise OSError('bus went away mid-shutdown')

    hw = Grumpy()
    n = MotorBridge(hw=hw)
    try:
        n._on_cmd(twist(vx=0.3))
        n.shutdown_hw()          # must not raise
        assert ('stop',) in hw.calls
    finally:
        n.destroy_node()


def test_shutdown_is_idempotent(node):
    n, hw = node
    n.shutdown_hw()
    n.shutdown_hw()
    assert hw.final_is_stopped


def test_watchdog_zeroes_stale_motion(node):
    n, hw = node
    n._on_cmd(twist(vx=0.3))
    assert not hw.final_is_stopped
    n._last_cmd = n.get_clock().now() - Duration(seconds=2.0)
    n._tick_watchdog()
    assert hw.final_is_stopped, \
        'layer-1 watchdog: silence while moving must zero the motors'


def test_watchdog_leaves_fresh_motion_alone(node):
    n, hw = node
    n._on_cmd(twist(vx=0.3))
    n._tick_watchdog()
    assert not hw.final_is_stopped


def test_watchdog_ignores_silence_at_rest(node):
    n, hw = node
    n._on_cmd(twist())
    n._last_cmd = n.get_clock().now() - Duration(seconds=10.0)
    n._tick_watchdog()
    assert ('stop',) not in hw.calls, \
        'nothing latched to expire — mirrors the deadman semantics'


def test_lateral_warned_once(node):
    n, hw = node
    n._on_cmd(twist(vx=0.1, vy=0.5))
    assert n._warned_lateral
    n._on_cmd(twist(vx=0.1, vy=0.5))     # second one must not raise/duplicate


# ------------------------------------------------------------------ SIGTERM

def test_sigterm_mid_motion_zeroes_motors(tmp_path):
    """Run the real node under SIMULATION=1, drive it, SIGTERM it, and read
    the journal the mock left behind: the last state must be stopped+closed."""
    record = str(tmp_path / 'motors.json')
    env = dict(os.environ,
               SIMULATION='1',
               RASPTANK_MOTOR_RECORD=record,
               ROS_DOMAIN_ID='75',
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4',
               PYTHONPATH=PKG_ROOT + os.pathsep + os.environ.get('PYTHONPATH', ''))
    proc = subprocess.Popen(
        [sys.executable, '-c',
         'from rasptank_base.motor_bridge_node import main; main()'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        ctx = None
        deadline = time.monotonic() + 20.0
        import rclpy.context
        ctx = rclpy.context.Context()
        rclpy.init(context=ctx, domain_id=75)
        pub_node = rclpy.create_node('sigterm_test_driver', context=ctx)
        pub = pub_node.create_publisher(Twist, '/cmd_vel', 10)

        # Drive until the journal shows motion (discovery included), then kill.
        moved = False
        while time.monotonic() < deadline:
            pub.publish(twist(vx=0.2))
            time.sleep(0.05)
            if os.path.exists(record):
                data = json.loads(open(record).read())
                if any(c[0] == 'set' and (c[1] or c[2]) for c in data['calls']):
                    moved = True
                    break
        assert moved, 'node never registered a moving command (discovery?)'

        proc.send_signal(signal.SIGTERM)
        rc = proc.wait(timeout=10.0)
        assert rc == 0, f'clean SIGTERM exit expected, got rc={rc}'
    finally:
        if proc.poll() is None:
            proc.kill()
        out = proc.stdout.read().decode(errors='replace')
        if ctx is not None:
            pub_node.destroy_node()
            rclpy.shutdown(context=ctx)

    data = json.loads(open(record).read())
    calls = [tuple(c) for c in data['calls']]
    assert data['closed'] is True, f'backend never closed; log:\n{out}'
    # After the last nonzero set there must be a stop (or explicit zero).
    last_moving = max(i for i, c in enumerate(calls)
                      if c[0] == 'set' and (c[1] or c[2]))
    tail = calls[last_moving + 1:]
    assert any(c[0] == 'stop' or (c[0] == 'set' and not (c[1] or c[2]))
               for c in tail), \
        f'SIGTERM left motors commanded; tail={tail}; log:\n{out}'
