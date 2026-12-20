"""RosGateway against real ROS 2 (#55). Runs where rclpy and the built autocobots_interfaces
are importable (CI, the dev container after colcon build); skipped elsewhere.

A fake safety stack (e-stop subscriber, /safety/reset, /safety/set_behavior_profile and
explanation / risk publishers) runs in the same process on an isolated ROS domain."""

import os
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
interfaces_msg = pytest.importorskip('autocobots_interfaces.msg')
interfaces_srv = pytest.importorskip('autocobots_interfaces.srv')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from autocobots_backend.db import Store  # noqa: E402
from autocobots_backend.ros_gateway import RosGateway  # noqa: E402


def wait_for(cond, timeout=5.0, step=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class FakeSafety(Node):
    def __init__(self):
        super().__init__('fake_safety')
        self.estops = []
        self.create_subscription(Bool, '/safety/estop', lambda m: self.estops.append(m.data), 10)
        self.create_service(Trigger, '/safety/reset', self._reset)
        self.create_service(interfaces_srv.SetBehaviorProfile, '/safety/set_behavior_profile',
                            self._profile)
        self.expl_pub = self.create_publisher(interfaces_msg.SafetyExplanation,
                                              '/safety/explanations', 10)
        self.risk_pub = self.create_publisher(interfaces_msg.RiskAssessment, '/safety/risk', 10)

    def _reset(self, _req, resp):
        resp.success, resp.message = True, 'latch cleared'
        return resp

    def _profile(self, req, resp):
        resp.success = req.profile in ('default', 'cautious', 'child_zone')
        resp.message = 'ok' if resp.success else f'unknown profile {req.profile}'
        return resp

    def stamp(self, msg, t):
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int(round((t % 1) * 1e9))
        return msg


@pytest.fixture
def ros():
    domain = 100 + os.getpid() % 100           # keep away from a running simulation
    rclpy.init(domain_id=domain)
    store = Store(':memory:')
    gw = RosGateway(store, risk_period_s=0.5, service_timeout_s=1.0)
    yield gw, store
    gw.shutdown()                               # also shuts rclpy down
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def fake(ros):
    node = FakeSafety()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield node
    ex.shutdown()
    node.destroy_node()


def test_commands_without_safety_stack_fail_cleanly(ros):
    gw, _ = ros
    t0 = time.monotonic()
    ok, msg = gw.reset()
    assert not ok and 'not available' in msg
    assert time.monotonic() - t0 < 3.0
    assert gw.set_profile('cautious')[0] is False


def test_commands_reach_the_safety_stack(ros, fake):
    gw, _ = ros
    assert gw.reset() == (True, 'latch cleared')
    assert gw.set_profile('cautious') == (True, 'ok')
    ok, msg = gw.set_profile('party_mode')
    assert not ok and 'unknown profile' in msg
    assert wait_for(lambda: gw.estop_pub.get_subscription_count() > 0)
    assert gw.estop(True)[0] and gw.estop(False)[0]
    assert wait_for(lambda: fake.estops == [True, False]), fake.estops


def test_live_explanations_and_risk_are_stored(ros, fake):
    gw, store = ros
    gw.set_profile('child_zone')
    assert wait_for(lambda: fake.expl_pub.get_subscription_count() > 0
                    and fake.risk_pub.get_subscription_count() > 0)
    e = interfaces_msg.SafetyExplanation(action=2, speed_limit_mps=0.1, risk_score=0.7,
                                         reason_code='YIELD_TO_CHILD', text='Yielding',
                                         related_track_ids=[3])
    fake.expl_pub.publish(fake.stamp(e, 12.5))
    for t, level in ((20.0, 1), (20.1, 1), (20.2, 4)):   # second LOW is throttled, CRITICAL kept
        r = interfaces_msg.RiskAssessment(risk_score=0.2 * (level + 1), level=level,
                                          has_dominant_track=True, dominant_track_id=3,
                                          min_distance_m=1.0, time_to_collision_s=-1.0)
        fake.risk_pub.publish(fake.stamp(r, t))
        time.sleep(0.05)
    assert wait_for(lambda: len(store.series('explanations', gw.live_run_id)) == 1
                    and len(store.series('risk', gw.live_run_id)) == 2)
    ex = store.series('explanations', gw.live_run_id)[0]
    assert ex['t'] == pytest.approx(12.5)
    assert (ex['reason_code'], ex['tracks'], ex['profile']) == ('YIELD_TO_CHILD', [3], 'child_zone')
    risk = store.series('risk', gw.live_run_id)
    assert [r['level'] for r in risk] == [1, 4]
    assert risk[0]['dominant_track'] == 3
    assert store.run(gw.live_run_id)['kind'] == 'live'
