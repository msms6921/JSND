"""Exercise pre-entry planning without starting ROS or the car."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.time import Time

from recovery_spliner import recovery_spliner_node as planner


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(planner, "time", SimpleNamespace(monotonic=lambda: 10.0))
    n = object.__new__(planner.ObstacleSpliner)
    n.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=10))
    n.get_logger = lambda: Mock()
    n.name = "offline"
    n._planning = n._skip_preview = n.measuring = False
    n.ot_wpnts = None
    n.min_candidates_lookahead_n = n.num_kappas = 20
    n.smooth_len, n.spline_scale = 1.0, 0.8
    n.gb_vmax = None
    n.map_filter = Mock(is_point_inside=lambda x, y: True)
    for topic in ("recovery_wpnts", "mrks", "ot_blended_wpnts", "ot_blended_mrks", "spline_samples"):
        setattr(n, topic + "_pub", Mock(get_subscription_count=lambda: 0))
    line = planner.WpntArray(wpnts=[
        planner.Wpnt(id=i, x_m=i / 10, s_m=i / 10, vx_mps=1.0) for i in range(150)])
    n.gb_cb(line)
    n.gb_scaled_cb(line)
    n.converter = SimpleNamespace(get_frenet=lambda x, y: (x, y))
    odom = planner.Odometry()
    odom.pose.pose.position.y = -0.55
    n.state_cb(odom)
    n.state_frenet_cb(odom)
    n.state_machine_cb(planner.String(data="GB_TRACK"))
    return n


@pytest.mark.parametrize("state,offset", [
    ("OVERTAKE", 0.0), ("GB_TRACK", -0.55), ("TRAILING", 0.05), ("START", -0.05)])
def test_candidate_before_recovery(node, state, offset):
    node.state = state
    node.cur_y = node.cur_d = offset
    node.loop()
    path = node.recovery_wpnts_pub.publish.call_args.args[0]
    assert path.header.frame_id == "map"
    assert path.wpnts[0].y_m == pytest.approx(offset)
    assert path.wpnts[-1].y_m == 0.0
    assert np.isfinite([w.kappa_radpm for w in path.wpnts]).all()
    assert node.state == state


def test_preview_rate_active_rate_and_clear(node):
    for _ in range(3):
        node.loop()
    assert node.recovery_wpnts_pub.publish.call_count == 2
    node.state = "RECOVERY"
    node.cur_d = 0.0
    node.loop()
    node.loop()
    assert node.recovery_wpnts_pub.publish.call_count == 4
    node.state = "GB_TRACK"
    node.loop()
    node.loop()
    for pub in (node.recovery_wpnts_pub, node.ot_blended_wpnts_pub):
        assert pub.publish.call_count == 5
        assert not pub.publish.call_args.args[0].wpnts


def test_overtake_prepares_blended_path_and_expires_old_seed(node):
    node.state = "OVERTAKE"
    node.blend_start_dist_m = 1.0
    node.blend_hold_max_sec = 0.5
    node.ot_wpnts_cb(planner.OTWpntArray(wpnts=[
        planner.Wpnt(x_m=i / 10, s_m=i / 10, y_m=node.cur_y, d_m=node.cur_d)
        for i in range(16)]))
    node.loop()
    blended = node.ot_blended_wpnts_pub.publish.call_args.args[0]
    assert [w.y_m for w in blended.wpnts[:10]] == [node.cur_y] * 10
    assert blended.wpnts[-1].y_m == 0.0
    node.ot_wpnts_stamp -= 0.51
    node.loop()
    node.loop()
    assert not node.ot_blended_wpnts_pub.publish.call_args.args[0].wpnts
    assert node.recovery_wpnts_pub.publish.call_args.args[0].wpnts


@pytest.mark.parametrize("field", ["_state_time", "_pose_time", "_frenet_time"])
def test_stale_stream_withdraws_paths_even_on_skipped_tick(node, field):
    node.loop()
    setattr(node, field, 9.89)
    node.loop()
    assert not node.recovery_wpnts_pub.publish.call_args.args[0].wpnts
    assert not node.ot_blended_wpnts_pub.publish.call_args.args[0].wpnts


def test_no_preview_near_line_or_with_invalid_pose(node):
    node.cur_d = 0.049
    node.loop()
    node.state = "OVERTAKE"
    node.cur_yaw = float("nan")
    node.loop()
    node.recovery_wpnts_pub.publish.assert_not_called()


def test_blocked_candidate_is_not_published_as_valid(node):
    node.map_filter.is_point_inside = lambda x, y: False
    node.loop()
    assert not node.recovery_wpnts_pub.publish.call_args.args[0].wpnts
