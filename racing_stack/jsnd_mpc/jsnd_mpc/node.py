"""JSND SIM-only controller. Only the executor thread may publish commands."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import json
from math import cos, sin
from pathlib import Path
from time import monotonic

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from f110_msgs.msg import BehaviorStrategy, ObstacleArray, WpntArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .control import Control
from .recovery_map import RecoveryMap
from .reference import RacingLine
from .safety import Deadline, StatePair, check_recovery_obstacles, check_static_path, fresh, stamp
from .telemetry import DriveSummary, Residuals, diagnostics
from .vehicle import load_vehicle
from .visualization import clear_prediction, prediction_markers


def set_pose(pose, z):
    pose.position.x, pose.position.y = float(z[0]), float(z[1])
    pose.orientation.w, pose.orientation.z = cos(z[2]/2), sin(z[2]/2)


def path(stamp_msg, points):
    msg = RosPath()
    msg.header.frame_id, msg.header.stamp = 'map', stamp_msg
    for point in points:
        item = PoseStamped()
        item.header = msg.header
        set_pose(item.pose, point)
        msg.poses.append(item)
    return msg


def footprint(stamp_msg, z, vehicle):
    marker = Marker()
    marker.header.frame_id, marker.header.stamp = 'map', stamp_msg
    marker.type, marker.ns = Marker.CUBE, 'mpc_footprint'
    marker.scale.x, marker.scale.y, marker.scale.z = vehicle.length, vehicle.width, 0.04
    marker.color.g, marker.color.b, marker.color.a = 0.8, 1.0, 0.45
    set_pose(marker.pose, z)
    return marker


class ControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        if self.declare_parameter('sim', False).value is not True:
            raise RuntimeError('mpc_controller requires sim:=true. No hardware support.')
        profile = self.declare_parameter('vehicle_profile', 'sim').value
        virtual = self.declare_parameter('virtual', True).value
        calibration = self.declare_parameter('calibration_file', '').value
        config = Path(get_package_share_directory('jsnd_mpc'))/'config'
        stack = Path(get_package_share_directory('stack_master'))/'config'
        self.p = load_vehicle(profile, calibration, stack, config)
        self.control = Control(self.p, config, stack)
        self.c = self.control.cfg
        self.metadata = json.dumps(dict(controller='MPCC', solver='acados SQP_RTI HPIPM',
                                        intervals_s=self.control.times.tolist(), vehicle=asdict(self.p), config=self.c,
                                        gym_ground_truth=True, virtual=virtual), allow_nan=False)
        self.get_logger().info(self.metadata)
        self.pair = StatePair()
        self.strategy = self.frenet = self.length = self.mux = self.line = None
        self.sent = deque(maxlen=12)
        self.last_reason = None
        self.last_view = 0.
        self.need_reset = False
        self.new_pose = False
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='mpcc')
        self.job = Deadline(self.c['timeout_ms']/1000)
        self.residuals = Residuals(self.control.times[0])
        self.summary = DriveSummary()
        self.drive = self.create_publisher(AckermannDriveStamped, '/vesc/high_level/ackermann_cmd', 1)
        self.info = self.create_publisher(String, '/mpc/diagnostics', 10)
        self.events = self.create_publisher(String, '/pitwall/events', 1)
        self.last_event = None
        self.recovering = False
        self.recovery_map = None
        self.obstacles = {}
        self.create_subscription(OccupancyGrid, '/map', self.map_callback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if virtual:
            for kind in ('static', 'dynamic'):
                self.obstacles[kind] = None
                self.create_subscription(ObstacleArray, f'/sim/{kind}_obstacles',
                                         lambda m, k=kind: self.obstacles.update({k: m}), 1)
        self.errors = self.create_publisher(String, '/mpc/residual', 10)
        self.meta = self.create_publisher(String, '/mpc/parameters', 1)
        self.pred = self.create_publisher(RosPath, '/mpc/predicted_path', 1)
        self.markers = self.create_publisher(MarkerArray, '/mpc/prediction_markers', 1)
        self.plan = self.create_publisher(RosPath, '/mpc/reference_path', 1)
        self.body = self.create_publisher(Marker, '/mpc/footprint', 1)
        self.create_subscription(Odometry, '/car_state/odom', lambda m: self.sample('odom', m), 5)
        self.create_subscription(JointState, '/mpc/sim_state', lambda m: self.sample('gt', m), 5)
        self.create_subscription(BehaviorStrategy, '/behavior_strategy', self.behavior, 1)
        self.create_subscription(Odometry, '/car_state/odom_frenet',
                                 lambda m: setattr(self, 'frenet', m), 1)
        self.create_subscription(WpntArray, '/global_waypoints_scaled', self.track, 1)
        self.create_subscription(AckermannDriveStamped, '/vesc/ackermann_cmd',
                                 lambda m: setattr(self, 'mux', m), 1)
        self.create_subscription(PoseWithCovarianceStamped, '/sim/initialpose',
                                 self.initial_pose,
                                 qos_profile_sensor_data)
        # A native solve releases the GIL. ROS never blocks on its result.
        self.ready = self.create_guard_condition(self.poll)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.002, self.poll, clock=steady)
        self.create_timer(self.control.times[0], self.tick, clock=steady)
        self.create_timer(1., self.report_status, clock=steady)

    def report_status(self):
        """Summarize controller readiness in Pitwall, independent of mux approval."""
        self.meta.publish(String(data=self.metadata))
        report = self.summary.take()
        if self.mux is not None and (report['previous_mux_matches'] or report['stop_commands']):
            self.get_logger().info('MPCC summary ' + json.dumps(report, allow_nan=False))
        if not self.events.get_subscription_count():
            self.last_event = None
            return
        if self.last_reason:
            event = 'MPCC stop — ' + self.last_reason
        elif self.recovering:
            event = 'MPCC low-speed re-entry'
        elif self.sent:
            event = 'MPCC ready | Keyboard: A auto, H manual'
        else:
            return
        if event != self.last_event:
            self.events.publish(String(data=event))
            self.last_event = event

    def track(self, msg):
        try:
            if msg.header.frame_id not in ('', 'map'):
                raise ValueError('racing line frame mismatch')
            candidate = RacingLine(msg.wpnts)
            if self.line is None or not np.array_equal(candidate.data, self.line.data):
                self.line = candidate
            self.length = msg.wpnts[-1].s_m
        except ValueError as exc:
            self.line = self.length = None
            self.stop(str(exc))

    def map_callback(self, msg):
        try:
            self.recovery_map = RecoveryMap.from_msg(msg)
        except ValueError as exc:
            self.recovery_map = None
            self.get_logger().warn(str(exc))

    def reset_inputs(self, reason):
        self.pair.clear()
        self.summary.last_angle = None
        self.strategy = self.frenet = self.mux = None
        self.stop(reason)

    def initial_pose(self, _msg):
        # Defer changes to the reference until the old worker has finished.
        self.new_pose = True
        self.reset_inputs('initial pose reset')

    def sample(self, channel, msg):
        try:
            pair = self.pair.add(channel, msg)
            if pair is not None:
                self.summary.observe(pair[1][6])
                for row in self.residuals.observe(*pair):
                    row['profile'] = self.p.profile
                    row['mux_match'] = self.matched(row['command_ns'])
                    row['mux_ns'] = stamp(self.mux) if self.mux is not None else None
                    self.errors.publish(String(data=json.dumps(row, allow_nan=False)))
        except ValueError as exc:
            self.reset_inputs(str(exc))

    def behavior(self, msg):
        if self.strategy is not None and stamp(msg) <= stamp(self.strategy):
            self.reset_inputs('strategy time reversal')
            return
        self.strategy = msg
        if (not msg.local_wpnts or msg.state not in ('GB_TRACK', 'START', 'RECOVERY',
                                                     'OVERTAKE', 'TRAILING')
                or (msg.state == 'TRAILING' and not msg.trailing_targets)):
            self.stop('missing path, target or unsupported state ' + msg.state)

    def check(self, t, strategy):
        now = self.get_clock().now().nanoseconds
        if not fresh(now, t, self.c['odom_age']):
            raise ValueError('stale or future odometry')
        if strategy is None or not fresh(now, stamp(strategy), self.c['strategy_age']):
            raise ValueError('missing, stale or future strategy')
        if strategy.header.frame_id not in ('', 'map'):
            raise ValueError('strategy frame mismatch')
        if strategy.state == 'TRAILING':
            f = self.frenet
            if f is None or not fresh(now, stamp(f), self.c['odom_age']):
                raise ValueError('missing or stale Frenet state')
            return f.pose.pose.position.x, f.twist.twist.linear.x
        return None

    def matched(self, t):
        # simple_mux preserves the exact command header when forwarding it.
        # Compare the serialized values too (manual, idle and E-stop can differ).
        if self.mux is None or stamp(self.mux) != t:
            return False
        return any(key == t and abs(self.mux.drive.speed-speed) < 1e-5
                   and abs(self.mux.drive.steering_angle-steer) < 1e-5
                   for key, speed, steer, _ in self.sent)

    def previous_input(self):
        if self.mux is not None:
            key = stamp(self.mux)
            if fresh(self.get_clock().now().nanoseconds, key, self.c['odom_age']):
                if self.matched(key):
                    return next(u for t, _, _, u in self.sent if t == key)
        return None

    def tick(self):
        try:
            self.poll()
            if self.job.future is not None:
                self.stop('worker busy')
                return
            if self.pair.latest is None:
                raise ValueError('waiting for synchronized Gym state')
            t, z = self.pair.latest
            frenet = self.check(t, self.strategy)
            if self.need_reset:
                self.control.reset(keep_recovery=not self.new_pose)
                self.new_pose = False
                self.need_reset = False
            previous = self.previous_input()
            if previous is None:
                self.control.last.fill(0.)  # no confirmed autonomous input yet
                self.control.steer_target = None
            else:
                self.control.last = previous.copy()
            if self.line is None or self.recovery_map is None:
                raise ValueError('waiting for scaled racing line and map')
            self.snapshot = t, z, self.strategy, self.recovery_map, self.line
            self.job.submit(self.pool, self.control.run, z, self.strategy, frenet, self.length,
                            self.recovery_map, self.line)
            self.job.future.add_done_callback(lambda _: self.ready.trigger() if self.context.ok() else None)
        except Exception as exc:
            self.stop(str(exc))

    def poll(self):
        try:
            result = self.job.poll()
            if result is None:
                return
            t, z, strategy, grid, line = self.snapshot
            if self.line is not line or line is None:
                raise ValueError('racing line changed during solve')
            if grid is not self.recovery_map or grid is None:
                raise ValueError('recovery map changed during solve')
            self.check(t, strategy)
            if self.strategy is not strategy:
                # Cancellation on new stop/cap/path while a solve was running.
                if self.strategy.state != strategy.state:
                    raise ValueError('strategy changed during solve')
                frenet = self.check(t, self.strategy)
                ref = self.control.ref.build(self.strategy, z, self.control.times,
                                             self.c['speed_max'], frenet, self.length, line)
                if result['speed'] > ref[0, 3]+1e-6:
                    raise ValueError('new lower speed cap')
                if self.control.ref.recovering != result['recovering']:
                    raise ValueError('recovery mode changed during solve')
                # Compare paths at the optimized progress, independent of
                # the nominal target speed used by the strategy.
                spatial = self.control.ref.spatial
                arc = result['progress']
                updated = np.column_stack([np.interp(arc, spatial[:, 5], spatial[:, j]) for j in (0, 1, 3)])
                shift = np.linalg.norm(updated[:, :2] - result['reference'][:, :2], axis=1)
                if shift.max() > self.c['recovery_exit']:
                    raise ValueError('recovery path changed during solve' if result['recovering']
                                     else 'strategy path changed during solve')
                if np.any(updated[:, 2]+1.e-5 < result['reference'][:, 3]):
                    raise ValueError('new lower speed cap')
                if result['recovering']:
                    result['recovery_end_m'] = self.control.ref.check_reentry(
                        result['states'], self.p.wheelbase)
                    result['offset_m'] = self.control.ref.offset
            if result['recovering']:
                check_recovery_obstacles(self.obstacles, self.get_clock().now().nanoseconds,
                                         self.c['strategy_age'], result['states'], self.control.times,
                                         self.control.body_length, self.control.body_width)
            elif 'static' in self.obstacles:
                check_static_path(self.obstacles['static'], self.get_clock().now().nanoseconds,
                                  self.c['strategy_age'], result['states'], self.control.times,
                                  self.control.body_length, self.c)
            if monotonic()-self.job.start >= self.job.timeout:
                raise TimeoutError('publish deadline')
            cmd = self.command(result['speed'], result['steer'])
            self.recovering = result['recovering']
            if self.last_reason is not None:
                self.last_view = 0.  # restore the preview on the first new solution
            self.last_reason = None
            self.sent.append((stamp(cmd), result['speed'], result['steer'], result['u']))
            self.residuals.add(t, z, result, stamp(cmd), strategy.state)
            data = diagnostics(self.p, z, result)
            data.update(status='feasible', reason='', stamp_ns=stamp(cmd), state_ns=t,
                        recovering=self.recovering, offset_m=result['offset_m'],
                        recovery_end_m=result['recovery_end_m'],
                        strategy_ns=stamp(strategy), state=strategy.state, profile=self.p.profile,
                        cycle_ms=1000*(monotonic()-self.job.start), u=result['u'].tolist(),
                        speed=result['speed'], steer=result['steer'],
                        steer_target=result['steer_target'], violation=False)
            data['previous_input_confirmed'] = self.previous_input() is not None
            self.summary.success(data)
            if self.mux is not None:
                data.update(mux_ns=stamp(self.mux), mux_speed=self.mux.drive.speed,
                            mux_steer=self.mux.drive.steering_angle)
            self.info.publish(String(data=json.dumps(data, allow_nan=False)))
            if monotonic()-self.last_view >= 0.1:
                self.last_view = monotonic()
                ts = rclpy.time.Time(nanoseconds=t).to_msg()
                self.plan.publish(path(ts, result['reference']))
                self.pred.publish(path(ts, result['states']))
                self.body.publish(footprint(ts, z, self.p))
                self.show_prediction(ts, result['states'])
        except Exception as exc:
            self.stop(str(exc))

    def show_prediction(self, ts, states=None):
        # Rendering is optional and must not veto an already accepted command.
        try:
            if self.markers.get_subscription_count():
                msg = clear_prediction(ts) if states is None else prediction_markers(
                    ts, states, self.control.times, self.control.body_length, self.control.body_width)
                self.markers.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'MPCC preview unavailable: {exc}', throttle_duration_sec=5.)

    def command(self, speed=0., steer=0.):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.speed, cmd.drive.steering_angle = speed, steer
        self.drive.publish(cmd)
        return cmd

    def stop(self, reason):
        self.job.valid = False
        self.need_reset = True
        self.residuals.clear()
        self.sent.clear()
        cmd = self.command()
        self.summary.stops[reason] += 1
        if self.pair.latest is not None and monotonic()-self.last_view >= 0.1:
            self.last_view = monotonic()
            t, z = self.pair.latest
            if fresh(self.get_clock().now().nanoseconds, t, self.c['odom_age']):
                self.body.publish(footprint(rclpy.time.Time(nanoseconds=t).to_msg(), z, self.p))
        if self.last_reason != reason:
            self.get_logger().warn('MPCC stop — '+reason, throttle_duration_sec=1.)
            self.last_reason = reason
            self.plan.publish(path(cmd.header.stamp, []))
            self.pred.publish(path(cmd.header.stamp, []))
            self.show_prediction(cmd.header.stamp)
        data = dict(
            status='stop', reason=reason, profile=self.p.profile, stamp_ns=stamp(cmd),
            speed=0., steer=0., state=self.strategy.state if self.strategy else None,
            violation=any(s in reason for s in ('infeasible', 'bounds', 'violation', 'footprint',
                                                 'obstacle in ')))
        if self.pair.latest is not None:
            t, z = self.pair.latest
            data.update(state_ns=t, vx=z[3], delta=z[6])
        if self.mux is not None:
            data.update(mux_ns=stamp(self.mux), mux_speed=self.mux.drive.speed,
                        mux_steer=self.mux.drive.steering_angle)
        self.info.publish(String(data=json.dumps(data)))


def main():
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.context.ok():
            node.command()
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
