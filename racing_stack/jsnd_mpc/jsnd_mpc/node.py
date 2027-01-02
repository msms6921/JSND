"""JSND MPCC controller. Only the executor thread may publish commands."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import json
from math import cos, sin
from pathlib import Path
import sys
from time import monotonic

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from f110_msgs.msg import BehaviorStrategy, ObstacleArray, WpntArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu, LaserScan
from std_msgs.msg import Float64, String
from visualization_msgs.msg import Marker, MarkerArray

from .avoid_hold import MIN_SPEED, AvoidHold
from .control import Control
from .fallback import Fallback, load_limits
from .gpr import CORRECTION_GAIN, ResidualGP
from .hardware import HardwareState
from .recovery_map import RecoveryMap
from .reference import ObstacleStop, PathStop, RacingLine, trailing_cap
from .safety import OBSTACLE_WAIT, Deadline, StatePair, check_recovery_obstacles, check_static_path, fresh, stamp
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
    # z is the CG. Draw the real outline around the body center.
    marker.pose.position.x += vehicle.body_offset*cos(z[2])
    marker.pose.position.y += vehicle.body_offset*sin(z[2])
    return marker


class Superseded(ValueError):
    """The strategy moved on during the solve. The result is unusable, the inputs are fine."""


class ControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        self.sim = self.declare_parameter('sim', False).value
        profile = self.declare_parameter('vehicle_profile', 'sim').value
        virtual = self.declare_parameter('virtual', True).value
        if not self.sim and (profile != 'jsnd_car' or virtual):
            raise RuntimeError('Hardware MPCC requires jsnd_car and physical sensors')
        calibration = self.declare_parameter('calibration_file', '').value
        model_path = self.declare_parameter('gpr_model', '').value
        speed_response = self.declare_parameter('car_speed_response', not self.sim).value
        if self.sim and speed_response:
            raise ValueError('car_speed_response requires real-car MPC')
        config = Path(get_package_share_directory('jsnd_mpc'))/'config'
        stack = Path(get_package_share_directory('stack_master'))/'config'
        self.p = load_vehicle(profile, calibration, stack, config)
        gpr = ResidualGP.load(model_path) if model_path else None
        self.control = Control(self.p, config, stack, hardware=not self.sim, gpr=gpr)
        self.c = self.control.cfg
        self.fallback = Fallback(self.control, load_limits(config))
        self.resume = None      # failure kind to clean up before the next solve
        self.served = False     # a fallback command was sent in this tick
        self.hold = AvoidHold(self.c, self.p.width)
        self.held = False       # self.strategy is the old avoidance path, slowing down
        self.waiting = False    # stopped for a standing object only
        self.clear_since = None # monotonic time since when nothing is in the way
        self.tracked = None
        self.metadata = json.dumps(dict(controller='MPCC', solver='acados SQP_RTI HPIPM',
                                        intervals_s=self.control.times.tolist(), vehicle=asdict(self.p), config=self.c,
                                        fallback=self.fallback.limits,
                                        gpr_points=len(gpr.points) if gpr is not None else 0,
                                        gpr_gain=CORRECTION_GAIN if gpr is not None else 0.,
                                        car_speed_response=speed_response,
                                        gym_ground_truth=self.sim, virtual=virtual), allow_nan=False)
        self.get_logger().info(self.metadata)
        if self.sim:
            self.pair = StatePair()
        else:
            from vesc_msgs.msg import VescStateStamped
            params = yaml.safe_load((stack/'CAR/vehicle_config.yaml').read_text())
            self.pair = HardwareState(self.p, params['vesc/**']['ros__parameters'], self.c['odom_age'],
                                      self.c['steer_delay'], speed_response=speed_response)
            self.slip_pub = self.create_publisher(String, '/mpc/slip', 10)
            for channel, message, topic in (
                    ('scan', LaserScan, '/scan'),
                    ('core', VescStateStamped, '/vesc/sensors/core'),
                    ('imu', Imu, '/vesc/sensors/imu_corrected'),
                    ('wheel', Odometry, '/vesc/odom'),
                    ('pf', Odometry, '/pf/pose/odom'),
                    ('servo', Float64, '/vesc/sensors/servo_position_command')):
                self.create_subscription(message, topic, lambda m, k=channel: self.sample(k, m),
                                         qos_profile_sensor_data)
        self.strategy = self.frenet = self.length = self.mux = self.line = None
        self.sent = deque(maxlen=12)
        self.plans = deque(maxlen=3)
        self.pending_plan = None
        self.retry_reason = None
        self.last_reason = None
        self.last_view = 0.
        self.need_reset = False
        self.new_pose = False
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='mpcc')
        self.job = Deadline(self.c['timeout_ms']/1000)
        self.residuals = Residuals(self.control.times[0])
        self.summary = DriveSummary()
        if not self.sim:
            self.create_subscription(Float64, '/vesc/commands/motor/speed',
                                     lambda msg: self.summary.motor('command', msg.data),
                                     qos_profile_sensor_data)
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
        if self.sim:
            self.create_subscription(JointState, '/mpc/sim_state', lambda m: self.sample('gt', m), 5)
        self.create_subscription(BehaviorStrategy, '/behavior_strategy', self.behavior, 1)
        self.create_subscription(ObstacleArray, '/tracking/obstacles',
                                 lambda m: setattr(self, 'tracked', m), 1)
        self.create_subscription(Odometry, '/car_state/odom_frenet',
                                 lambda m: setattr(self, 'frenet', m), 1)
        self.create_subscription(WpntArray, '/global_waypoints_scaled', self.track, 1)
        self.create_subscription(AckermannDriveStamped, '/vesc/ackermann_cmd',
                                 self.mux_feedback if speed_response else lambda m: setattr(self, 'mux', m), 1)
        self.create_subscription(PoseWithCovarianceStamped, '/sim/initialpose' if self.sim else '/initialpose',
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
            event = 'MPCC ready | Keyboard: A auto, H manual' if self.sim else 'MPCC ready | CAR'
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
            if self.sim:
                pair = self.pair.add(channel, msg)
            else:
                now = self.get_clock().now().nanoseconds
                pair = self.pair.add(channel, msg, now)
                if channel == 'core':
                    self.summary.motor('measured', msg.state.speed)
                if pair is not None:
                    t, z = pair
                    data = self.pair.slip(t, z, now)
                    self.slip_pub.publish(String(data=json.dumps(data, allow_nan=False)))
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
        self.strategy, self.held = msg, False
        if (not msg.local_wpnts or msg.state not in ('GB_TRACK', 'START', 'RECOVERY',
                                                     'OVERTAKE', 'TRAILING')
                or (msg.state == 'TRAILING' and not msg.trailing_targets)):
            self.stop('missing path, target or unsupported state ' + msg.state)
            return
        if msg.state in ('OVERTAKE', 'GB_TRACK'):
            if self.last_reason is None and not self.recovering and self.previous_input() is not None:
                self.hold.remember(msg)
        elif msg.state != 'TRAILING':
            self.hold.clear()
        elif self.hold.path is not None:
            self.hold_path(msg)
        if self.held or not self.blocked(msg):
            self.clear_since = monotonic() if self.clear_since is None else self.clear_since
        else:
            self.clear_since = None

    def hold_path(self, msg):
        """Replace a sudden trailing stop by slowing down on the path driven so far."""
        now, seen = self.get_clock().now().nanoseconds, self.tracked
        if (self.pair.latest is None or seen is None or seen.header.frame_id != 'map'
                or not fresh(now, stamp(seen), self.c['strategy_age'])
                or not fresh(now, self.pair.latest[0], self.c['odom_age'])):
            self.hold.clear()
            return
        first = self.hold.since is None
        held = self.hold.apply(monotonic(), self.pair.latest[1], msg, seen.obstacles)
        if held is not None:
            self.strategy, self.held = held, True
            if first:
                self.get_logger().info('MPCC path blocked: slowing down on the old path')

    def blocked(self, msg):
        """A standing object ahead leaves no useful speed."""
        if msg.state != 'TRAILING' or self.frenet is None or self.length is None:
            return False
        f, v = self.frenet, self.pair.latest[1][3] if self.pair.latest else 0.
        try:
            cap = trailing_cap(msg.trailing_targets,
                               (f.pose.pose.position.x, f.twist.twist.linear.x), self.length, v)
        except ObstacleStop:
            return True
        except ValueError:
            return False    # reported by the solve
        return cap < MIN_SPEED and all(o.is_static for o in msg.trailing_targets)

    def may_wait(self, exc):
        return isinstance(exc, ObstacleStop) or (self.held and isinstance(exc, PathStop))

    def check(self, t, strategy):
        now = self.get_clock().now().nanoseconds
        if not self.sim:
            self.pair.check(now)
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

    def mux_feedback(self, msg):
        self.mux = msg
        speed = msg.drive.speed if self.matched(stamp(msg)) else 0.
        self.pair.add_speed_command(self.get_clock().now().nanoseconds, speed)

    def previous_input(self):
        if self.mux is not None:
            key = stamp(self.mux)
            if fresh(self.get_clock().now().nanoseconds, key, self.c['odom_age']):
                if self.matched(key):
                    return next(u for t, _, _, u in self.sent if t == key)
        return None

    def confirmed_plans(self, t, previous):
        # A published command alone is not evidence of autonomous driving.
        # Require an exact mux echo on consecutive ticks and never cache a
        # fallback. A new strategy mode, map or line starts a new history.
        pending, self.pending_plan = self.pending_plan, None
        if previous is None or pending is None:
            self.plans.clear()
            return ()
        cmd_ns, state_ns, mode, line, grid, inputs = pending
        if (stamp(self.mux) != cmd_ns or self.mux.drive.speed <= 0 or
                self.strategy.state != mode or self.line is not line or
                self.recovery_map is not grid or t <= state_ns):
            self.plans.clear()
            return ()
        self.plans.appendleft((state_ns, inputs))
        return tuple((t-source, u) for source, u in self.plans)

    def tick(self):
        try:
            self.served = False
            self.poll()
            if self.job.future is not None and not self.job.valid and self.job.future.done():
                self.job.poll()  # drop an expired result, the worker is free again
            if self.job.future is not None:
                if not self.served:
                    self.recover('worker busy')
                return
            if self.pair.latest is None:
                if not self.sim:
                    self.pair.check(self.get_clock().now().nanoseconds)
                    raise ValueError('waiting for EKF state')
                raise ValueError('waiting for synchronized Gym state')
            t, z = self.pair.latest
            frenet = self.check(t, self.strategy)
            if self.waiting and (self.clear_since is None
                                 or monotonic()-self.clear_since < self.c['resume_clear_s']):
                # One missed detection must not start the car.
                self.stop(self.last_reason, wait=True)
                return
            if self.need_reset:
                self.control.reset(keep_recovery=not self.new_pose)
                self.new_pose = False
                self.need_reset = False
            elif self.resume is not None:
                # The discarded solve may have changed these targets.
                mode, speed, timed_out = self.resume
                self.control.speed_target = speed if mode == 'plan_continuation' else None
                self.control.steer_target = None
                if not timed_out:
                    self.control.mode = None  # reseed after an optimizer failure
            self.resume = None
            previous = self.previous_input()
            if previous is None:
                self.control.last.fill(0.)  # no confirmed autonomous input yet
                self.control.steer_target = None
                self.control.speed_target = None
            else:
                self.control.last = previous.copy()
                if not self.sim and self.control.speed_target is not None:
                    # Repeated feedback for one mux stamp must not ramp up
                    # the target again before the next command is confirmed.
                    self.control.speed_target = min(self.control.speed_target, self.mux.drive.speed)
            if self.line is None or self.recovery_map is None:
                raise ValueError('waiting for scaled racing line and map')
            # Plan from where the car is when a new command can act.
            self.lead = z[None] if self.sim else self.pair.ahead(t, z)
            z = self.lead[-1]
            self.snapshot = t, z, self.strategy, self.recovery_map, self.line
            history = self.confirmed_plans(t, previous)
            self.retry_reason = None
            self.job.submit(self.pool, self.control.run, z, self.strategy, frenet, self.length,
                            self.recovery_map, self.line, history,
                            None, None if self.sim else self.lead)
            self.job.future.add_done_callback(lambda _: self.ready.trigger() if self.context.ok() else None)
        except Exception as exc:
            self.stop(str(exc), wait=self.may_wait(exc))

    def retry_strategy(self, reason, result):
        # Discard the old output. Only a new solve on the updated strategy
        # can authorize motion, and it must fit the original deadline.
        if self.retry_reason or result.get('fallback_age_ns') is not None:
            raise Superseded(reason)
        previous = self.previous_input()
        if previous is None or self.mux.drive.speed <= 0:
            raise Superseded(reason)
        t, z, _, grid, line = self.snapshot
        frenet = self.check(t, self.strategy)
        self.retry_reason = reason
        self.plans.clear()
        self.control.last = previous.copy()
        self.control.steer_target = None
        # Continue from the confirmed command. Falling back to the measured speed
        # would cut the motor command at every change of plan while pulling away.
        # The new path cap still applies, and a braking input drops it at once.
        self.control.speed_target = (min(z[3], self.mux.drive.speed) if self.sim
                                     else self.mux.drive.speed)
        self.snapshot = t, z, self.strategy, grid, line
        self.job.retry(self.pool, self.control.run, z, self.strategy, frenet, self.length,
                       grid, line, (), self.job.start+self.job.timeout)
        self.job.future.add_done_callback(lambda _: self.ready.trigger() if self.context.ok() else None)

    def poll(self):
        try:
            try:
                result = self.job.poll()
            except Exception as exc:
                # The fallback rechecks every input, the path, map and obstacles.
                self.recover(str(exc), timed_out='timeout' in str(exc), wait=self.may_wait(exc))
                return
            if result is None:
                return
            t, z, strategy, grid, line = self.snapshot
            if self.line is not line or line is None:
                raise ValueError('racing line changed during solve')
            if grid is not self.recovery_map or grid is None:
                raise ValueError('recovery map changed during solve')
            self.check(t, strategy)
            age_ns = result.get('fallback_age_ns')
            if age_ns is not None:
                now = self.get_clock().now().nanoseconds
                if (not fresh(now, t-age_ns, min(.1, self.c['odom_age'])) or
                        self.previous_input() is None or stamp(self.mux) != self.sent[-1][0] or
                        not 0 < result['speed'] <= min(z[3], self.mux.drive.speed)+1e-6):
                    raise ValueError('fallback stale or unconfirmed')
            if self.strategy is not strategy:
                # Cancellation on new stop/cap/path while a solve was running.
                if self.strategy.state != strategy.state:
                    return self.retry_strategy('strategy changed during solve', result)
                frenet = self.check(t, self.strategy)
                ref = self.control.ref.build(self.strategy, z, self.control.times,
                                             self.control.target_max, frenet, self.length, line)
                if result['speed'] > ref[0, 3]+1e-6:
                    return self.retry_strategy('new lower speed cap', result)
                if self.control.ref.recovering != result['recovering']:
                    raise Superseded('recovery mode changed during solve')
                # Compare paths at the optimized progress, independent of
                # the nominal target speed used by the strategy.
                spatial = self.control.ref.spatial
                arc = result['progress']
                updated = np.column_stack([np.interp(arc, spatial[:, 5], spatial[:, j]) for j in (0, 1, 3)])
                shift = np.linalg.norm(updated[:, :2] - result['reference'][:, :2], axis=1)
                if shift.max() > self.c['recovery_exit']:
                    # The avoidance path often moves while the car pulls away.
                    # Solve again on the new one. Bridging would cut the speed.
                    return self.retry_strategy('recovery path changed during solve' if result['recovering']
                                               else 'strategy path changed during solve', result)
                if np.any(updated[:, 2]+1.e-5 < result['reference'][:, 3]):
                    return self.retry_strategy('new lower speed cap', result)
                if result['recovering']:
                    result['recovery_end_m'] = self.control.ref.check_reentry(
                        result['states'], self.p.wheelbase)
                    result['offset_m'] = self.control.ref.offset
            self.check_obstacles(result['states'], self.control.times, result['recovering'], age_ns is not None)
            if monotonic()-self.job.start >= self.job.timeout:
                raise TimeoutError('publish deadline')
            # Zero at the end of the slowed path is also waiting for the object.
            cmd = self.command(result['speed'], result['steer'], wait=self.held and result['speed'] == 0.)
            self.recovering = result['recovering']
            if self.last_reason is not None:
                self.last_view = 0.  # restore the preview on the first new solution
            self.last_reason = None
            self.waiting = False
            self.sent.append((stamp(cmd), result['speed'], result['steer'], result['u']))
            overtaking = strategy.state == 'OVERTAKE' and not result['recovering']
            if age_ns is None:
                self.fallback.accept(t, result, overtaking)
            else:
                self.fallback.command = result['speed'], result['steer_target'], result['u']
            if age_ns is None and result['speed'] > 0:
                self.pending_plan = (stamp(cmd), t, strategy.state, line, grid, result['inputs'])
            else:
                self.plans.clear()
                self.pending_plan = None
            delay_ns = 0 if self.sim else round(self.c['steer_delay']*1e9)
            self.residuals.add(t+delay_ns, z, result, stamp(cmd), strategy.state)
            data = diagnostics(self.p, z, result)
            data.update(status='feasible', reason='', stamp_ns=stamp(cmd), state_ns=t,
                        recovering=self.recovering, offset_m=result['offset_m'],
                        recovery_end_m=result['recovery_end_m'],
                        strategy_ns=stamp(strategy), state=strategy.state, profile=self.p.profile,
                        cycle_ms=1000*(monotonic()-self.job.start), u=result['u'].tolist(),
                        speed=result['speed'], steer=result['steer'],
                        steer_target=result['steer_target'], violation=False,
                        at_edge=result['at_edge'], edge_slack_m=result['edge_slack_m'])
            data['previous_input_confirmed'] = self.previous_input() is not None
            if age_ns is not None:
                data.update(status='fallback', reason='acados QP failure',
                            fallback_age_ms=age_ns*1e-6)
            if self.retry_reason:
                data['replanned_for'] = self.retry_reason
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
                self.body.publish(footprint(ts, self.lead[0], self.p))
                self.show_prediction(ts, result['states'])
        except (TimeoutError, Superseded) as exc:
            self.recover(str(exc))
        except Exception as exc:
            self.stop(str(exc), wait=self.may_wait(exc))

    def check_obstacles(self, states, intervals, recovering, replay=True):
        now = self.get_clock().now().nanoseconds
        if recovering or replay:
            check_recovery_obstacles(self.obstacles, now, self.c['strategy_age'], states, intervals,
                                     self.control.body_length, self.control.body_width)
        if not recovering and 'static' in self.obstacles:
            check_static_path(self.obstacles['static'], now, self.c['strategy_age'], states, intervals,
                              self.control.body_length, self.c)

    def recover(self, reason, timed_out=True, wait=False):
        """Bridge a failed solve. Bad inputs, obstacles or expiry still stop at once."""
        self.served = True
        self.job.valid = False
        if self.fallback.command is None:
            self.stop(reason, wait)
            return
        begin = monotonic()
        try:
            if self.pair.latest is None or self.line is None or self.recovery_map is None:
                raise ValueError('missing state, racing line or map')
            t, z = self.pair.latest
            frenet = self.check(t, self.strategy)
            if not self.sim:
                z = self.pair.ahead(t, z)[-1]   # plans are stored in the same frame
            out = self.fallback.step(begin, t, z, self.strategy, frenet, self.length, self.line,
                                     self.recovery_map, self.check_obstacles)
        except Exception as exc:
            self.stop(f'{reason} ({exc})', wait=self.may_wait(exc))
            return
        cmd = self.command(out['speed'], out['steer'])
        self.sent.append((stamp(cmd), out['speed'], out['steer'], out['u']))
        self.plans.clear()
        self.pending_plan = None
        self.resume = out['mode'], out['speed'], timed_out
        self.summary.bridged[out['mode']] += 1
        self.get_logger().warn(f"MPCC {out['mode']} — {reason} {out['refused']}", throttle_duration_sec=1.)
        self.info.publish(String(data=json.dumps(dict(
            status=out['mode'], reason=reason, refused=out['refused'], profile=self.p.profile,
            stamp_ns=stamp(cmd), state_ns=t, state=self.strategy.state, vx=z[3], delta=z[6],
            speed=out['speed'], steer=out['steer'], u=out['u'].tolist(),
            fallback_ms=1000*(monotonic()-begin), violation=False))))

    def show_prediction(self, ts, states=None):
        # Rendering is optional and must not veto an already accepted command.
        try:
            if self.markers.get_subscription_count():
                msg = clear_prediction(ts) if states is None else prediction_markers(
                    ts, states, self.control.times, self.control.body_length, self.control.body_width)
                self.markers.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'MPCC preview unavailable: {exc}', throttle_duration_sec=5.)

    def command(self, speed=0., steer=0., wait=False):
        cmd = AckermannDriveStamped()
        cmd.header.frame_id = OBSTACLE_WAIT if wait else ''
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.drive.speed, cmd.drive.steering_angle = speed, steer
        self.drive.publish(cmd)
        return cmd

    def stop(self, reason, wait=False):
        """Command zero. wait: only a standing object is in the way, the inputs are fine."""
        self.job.valid = False
        self.waiting = wait
        self.hold.clear()
        self.need_reset = True
        self.fallback.clear()
        self.residuals.clear()
        self.sent.clear()
        self.plans.clear()
        self.pending_plan = None
        cmd = self.command(wait=wait)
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
            status='stop', reason=reason, waiting=wait, profile=self.p.profile, stamp_ns=stamp(cmd),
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
    # The solver thread shares the GIL with the ROS callbacks. The default 5 ms
    # switch interval can use up the 16 ms cycle budget in a few handoffs.
    sys.setswitchinterval(0.0005)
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
