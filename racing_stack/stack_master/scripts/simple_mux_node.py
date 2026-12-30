#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from ackermann_msgs.msg import AckermannDriveStamped
from copy import deepcopy


class SimpleMuxNode(Node):

    def __init__(self):
        super().__init__('simple_mux')

        self.declare_parameter('out_topic',                      'low_level/ackermann_cmd_mux/output')
        self.declare_parameter('in_topic',                       'high_level/ackermann_cmd')
        self.declare_parameter('joy_topic',                      '/joy')
        self.declare_parameter('game_controller_mapping',        False)
        self.declare_parameter('keyboard_joy_topic',             '/joy_keyboard')
        self.declare_parameter('ego_control_topic',              '/ego/use_keyboard')
        self.declare_parameter('scan_topic',                     '/scan')
        self.declare_parameter('odom_topic',                     '/vesc/odom')
        self.declare_parameter('rate_hz',                        50.0)
        self.declare_parameter('joy_max_speed',                  4.0)
        self.declare_parameter('joy_max_steer',                  0.4)
        self.declare_parameter('joy_freshness_threshold',        1.0)
        self.declare_parameter('servo_min',                      0.15)
        self.declare_parameter('servo_max',                      0.85)
        self.declare_parameter('steering_angle_to_servo_offset', 0.5)
        self.declare_parameter('steering_angle_to_servo_gain',  -1.2135)
        self.declare_parameter('sim',  False)
        # initial human-drive source; the pitwall panel can flip it at runtime
        # via ego_control_topic. False = joy, True = keyboard (/joy_keyboard).
        self.declare_parameter('use_keyboard', False)
        p = lambda name: self.get_parameter(name).value

        out_topic          = p('out_topic')
        in_topic           = p('in_topic')
        joy_topic          = p('joy_topic')
        keyboard_joy_topic = p('keyboard_joy_topic')
        ego_control_topic  = p('ego_control_topic')
        scan_topic         = p('scan_topic')
        odom_topic         = p('odom_topic')

        self.declare_parameter('hardware_mpcc', False)
        self.hardware_mpcc = p('hardware_mpcc')
        self.sim = p('sim')
        # SDL layout applies to physical pads only.
        self.declare_parameter("game_controller_mapping", False)
        self.joy_steer_axis, self.joy_lb, self.joy_rb = (
            (2, 9, 10) if p('game_controller_mapping') else (3, 4, 5))
        if self.hardware_mpcc:
            from jsnd_mpc.safety import OBSTACLE_WAIT
            from jsnd_mpc.vehicle import vesc_forward_limit
            self.wait_frame = OBSTACLE_WAIT
            # [s] how long a stop for a standing obstacle stays armed
            self.declare_parameter('obstacle_wait_s', 10.0)
            self.obstacle_wait_s = p('obstacle_wait_s')
            self.declare_parameter('mpcc_vehicle_config', '')
            self.auto_max_speed = vesc_forward_limit(p('mpcc_vehicle_config'))
            self.get_logger().info(f'MPCC idle (VESC limit {self.auto_max_speed:.3f} m/s): '
                                   'with neutral sticks, RB toggles auto/manual, LB selects '
                                   'manual (again: idle). A stop requires a new press.')
        self.pad = None
        self.released = False
        self.moved = False      # drove by itself since the last RB press
        self.wait_since = None
        self.max_speed               = p('joy_max_speed')
        self.max_steer               = p('joy_max_steer')
        self.joy_freshness_threshold = p('joy_freshness_threshold')

        servo_offset = p('steering_angle_to_servo_offset')
        servo_gain   = p('steering_angle_to_servo_gain')
        self.servo_max_abs = min(
            abs((p('servo_max') - servo_offset) / servo_gain),
            abs((p('servo_min') - servo_offset) / servo_gain),
        )
        

        # start idle in every mode (sim included): nothing is published until a
        # human engages via the joy/keyboard A button (-> autodrive) or H (-> humandrive).
        self.current_host = None
        self.human_drive  = None
        self.autodrive    = None
        self.scan         = None
        self.odom         = None
        # Ego human-drive input source: initial value from the use_keyboard param,
        # then overridable at runtime by the pitwall panel via ego_control_topic.
        # False = joy (physical pad on joy_topic), True = keyboard (keyboard_joy_topic).
        self.use_keyboard = p('use_keyboard')
        self._prev_buttons = {}   # src -> (LB, RB) of the last Joy msg (toggle edges)

        self.create_subscription(AckermannDriveStamped, in_topic,           self._drive_cb,         10)
        self.create_subscription(Joy,                   joy_topic,          self._joy_cb,           10)
        self.create_subscription(Joy,                   keyboard_joy_topic, self._joy_keyboard_cb,  10)
        self.create_subscription(Bool,                  ego_control_topic,  self._ego_control_cb,   10)
        # The LiDAR TTC filter only serves the non-hardware-MPCC modes.
        self.estop = None
        if not self.hardware_mpcc:
            self.declare_parameter('use_estop', False)
            if p('use_estop'):
                from controller.estop import EStop

                self.estop = EStop(self)
                self.create_subscription(LaserScan, scan_topic, self._scan_cb, qos_profile_sensor_data)
                self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)

        self.drive_pub = self.create_publisher(AckermannDriveStamped, out_topic, 10)
        self.create_timer(1.0 / p('rate_hz'), self._loop)

    def _scan_cb(self, msg): self.scan = msg
    def _odom_cb(self, msg): self.odom = msg
    def _drive_cb(self, msg): self.autodrive = msg

    def _is_fresh(self, msg):
        if msg is None:
            return False
        dt = (self.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if self.hardware_mpcc:
            return 0 <= dt < (.25 if isinstance(msg, Joy) else .10)
        return abs(dt) < self.joy_freshness_threshold

    def _clip(self, msg):
        out = deepcopy(msg)
        out.drive.steering_angle = max(-self.servo_max_abs, min(self.servo_max_abs, out.drive.steering_angle))
        return out

    def _loop(self):
        zero = AckermannDriveStamped()
        zero.header.stamp = self.get_clock().now().to_msg()
        disarmed = None

        if self.current_host is None:
            return
        elif self.hardware_mpcc and not self._is_fresh(self.pad):
            if self.current_host == 'autodrive':
                disarmed = 'stale gamepad'
            self.current_host = 'idle'
            self.released = False
            out = zero
        elif self.current_host == 'autodrive' and self._is_fresh(self.autodrive):
            out = deepcopy(self.autodrive)
        elif self.current_host == 'humandrive' and self._is_fresh(self.human_drive):
            # out = self._clip(self.human_drive)
            out = deepcopy(self.human_drive)
        else:
            out = zero

        if self.estop is not None:
            out = self.estop.should_stop(self.scan, self.odom, out)

        if self.hardware_mpcc:
            # Never resume autonomous motion after a stop without a new press,
            # except for a short wait behind a standing obstacle.
            # AckermannDrive.speed is serialized as float32.
            if self._waiting(out):
                out = zero
            elif ((self.current_host == 'autodrive' and not 0. < out.drive.speed <= self.auto_max_speed + 1e-6)
                    or not abs(out.drive.steering_angle) <= self.max_steer + 1e-6):
                if self.current_host == 'autodrive':
                    disarmed = (f'speed={out.drive.speed:.3f}, steer={out.drive.steering_angle:.3f}, '
                                f'fresh={self._is_fresh(self.autodrive)}. Check /mpc/diagnostics.')
                self.current_host = 'idle'
                out = zero
        self.drive_pub.publish(out)
        if disarmed:
            self.get_logger().warn(f'MPCC auto disarmed: {disarmed}')

    def _waiting(self, out):
        """MPCC stopped a moving car for an obstacle only, and may start again by itself."""
        if self.current_host != 'autodrive':
            self.moved, self.wait_since = False, None
            return False
        if out.drive.speed != 0. or getattr(out.header, 'frame_id', '') != self.wait_frame:
            self.moved = self.moved or out.drive.speed > 0.
            self.wait_since = None
            return False
        now = self.get_clock().now()
        if self.moved and self.wait_since is None:
            self.wait_since = now
            self.get_logger().warn('MPCC waiting for an obstacle, autonomy stays ARMED: '
                                   'the car starts by itself. LB cancels.')
        return self.moved and (now - self.wait_since).nanoseconds < self.obstacle_wait_s * 1e9

    def _ego_control_cb(self, msg):
        if not self.hardware_mpcc:
            self.use_keyboard = bool(msg.data)

    def _joy_cb(self, msg):
        # physical pad: honoured only while joy is the selected source
        if self.hardware_mpcc:
            before = self.current_host
            self._hardware_pad(msg)
            if self.current_host != before:
                self.get_logger().info(f'MPCC pad: {before} -> {self.current_host}')
        elif not self.use_keyboard:
            self._handle_joy(msg, 'joy')

    def _joy_keyboard_cb(self, msg):
        # keyboard_joy_node: honoured only while keyboard is the selected source
        if self.use_keyboard and not self.hardware_mpcc:
            self._handle_joy(msg, 'keyboard')

    def _hardware_pad(self, msg):
        # Only the physical pad can arm hardware MPCC. A held button at
        # startup or after a dropout is not a new press.
        if not self._is_fresh(self.pad):
            self.released = False
            if self.current_host is not None:
                self.current_host = 'idle'
        self.pad = msg
        valid = (self._is_fresh(msg) and len(msg.buttons) > self.joy_rb and len(msg.axes) >= 4
                 and all(abs(a) <= 1. for a in msg.axes[:4])
                 and not all(a == 1. for a in msg.axes[:4]))
        manual = valid and bool(msg.buttons[self.joy_lb])
        auto = valid and bool(msg.buttons[self.joy_rb])
        neutral = valid and max(abs(msg.axes[1]), abs(msg.axes[self.joy_steer_axis])) <= .05
        pressed = self.released and manual != auto
        self.released = valid and not manual and not auto
        if (not valid or (manual and auto)
                or (self.current_host == 'autodrive' and not neutral)):
            # Bad input, both buttons, or a stick moved during auto: stop.
            if self.current_host is not None:
                self.current_host = 'idle'
        elif pressed and manual and self.current_host == 'humandrive':
            self.current_host = 'idle'
        elif pressed and neutral:
            # RB alternates auto and manual. LB never arms auto.
            self.current_host = ('autodrive' if auto and self.current_host != 'autodrive'
                                 else 'humandrive')
        if self.current_host == 'humandrive':
            drive = AckermannDriveStamped()
            drive.header = msg.header
            drive.drive.speed = 0. if neutral else msg.axes[1] * min(1., self.max_speed)
            drive.drive.steering_angle = 0. if neutral else msg.axes[self.joy_steer_axis] * self.max_steer
            self.human_drive = drive

    def _handle_joy(self, msg, src='joy'):
        # In SIM the physical RB button is an on/off toggle. Hardware MPCC uses _hardware_pad.
        steer_axis, lb, rb = ((self.joy_steer_axis, self.joy_lb, self.joy_rb)
                              if src == 'joy' else (3, 4, 5))
        human = len(msg.buttons) > lb and bool(msg.buttons[lb])
        auto = len(msg.buttons) > rb and bool(msg.buttons[rb])
        prev_human, prev_auto = self._prev_buttons.get(src, (False, False))
        self._prev_buttons[src] = (human, auto)

        if human and not prev_human:
            if self.current_host == 'humandrive':
                self.current_host = 'idle'
                self.get_logger().info('human drive OFF (LB)')
            else:
                self.current_host = 'humandrive'
                self.get_logger().info('human drive ON (LB)')
        elif auto and not prev_auto:
            if self.sim and src == 'joy' and self.current_host == 'autodrive':
                self.current_host = 'idle'
                self.get_logger().info('autodrive OFF (RB)')
            else:
                self.current_host = 'autodrive'
                self.get_logger().info('autodrive ON (RB)')

        if self.current_host == 'humandrive':
            drive = AckermannDriveStamped()
            drive.header.stamp = self.get_clock().now().to_msg()
            drive.drive.steering_angle = (msg.axes[steer_axis] * self.max_steer
                                          if len(msg.axes) > steer_axis else 0.0)
            drive.drive.speed          = msg.axes[1] * self.max_speed  if len(msg.axes) > 1 else 0.0
            self.human_drive = drive


def main(args=None):
    rclpy.init(args=args)
    node = SimpleMuxNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
