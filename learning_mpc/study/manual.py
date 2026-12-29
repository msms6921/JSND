"""Operator-run F710 capture. No autonomy, simulated pad, reverse or moving gear changes."""
import argparse
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
import yaml
from sensor_msgs.msg import Joy, LaserScan, Imu
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from vesc_msgs.msg import VescStateStamped
from std_msgs.msg import Float64
from controller.estop import EStop

from .handset import Handset
from .recorder import (BRAKE, CORE, EKF, ECHO, IMU, MOTOR, MUX, REQUIRED, ROOT,
                       WHEEL, record)
from .steps import LEVELS, ROLES

MAP = '12_29_3'
SHARE = ROOT/'install/stack_master/share/stack_master'
CONFIG = SHARE/'config'
PORT = Path('/dev/serial/by-id/usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00')
PF = '/pf/pose/odom'
WATCH = (*REQUIRED, '/joy', '/scan', PF, BRAKE, '/vesc/commands/servo/position')
LIMITS = (.8,) + LEVELS


def session_config(limit):
    cfg = yaml.safe_load((CONFIG/'CAR/vehicle_config.yaml').read_text())
    v = cfg['vesc/**']['ros__parameters']
    if (limit not in LIMITS or v['speed_to_erpm_gain'] != 4614. or
            v['speed_to_erpm_offset'] != 0 or not v['brake_control_enabled']
            or not 0 < limit*4614 <= v['speed_max']):
        raise ValueError('속도 환산 또는 제동 설정 오류')
    v.update(port=str(PORT), speed_min=0., speed_max=limit*4614.)
    return cfg


def commands(vehicle):
    """Start individual local nodes to avoid switching to the shared race DDS domain."""
    result = {}
    def add(name, pkg, exe, files=(), params=(), remaps=(), vesc=False):
        binary = Path(get_package_prefix(pkg))/'lib'/pkg/exe
        if not os.access(binary, os.X_OK):
            raise ValueError(f'실행 파일 없음 {binary}')
        cmd = [str(binary), '--ros-args', '-r', '__node:='+name]
        if vesc:
            cmd += ['-r', '__ns:=/vesc']
        for path in files:
            if not path.is_file():
                raise ValueError(f'설정 누락 {path}')
            cmd += ['--params-file', str(path)]
        for item in params:
            cmd += ['-p', item]
        for item in remaps:
            cmd += ['-r', item]
        result[name] = cmd

    add('joy_node','joy','joy_node',params=['device_name:=Logitech Gamepad F710',
        'autorepeat_rate:=50.0','deadzone:=0.05'])
    add('urg_node','urg_node','urg_node_driver',[vehicle])
    add('static_tf_publisher','stack_master','static_tf_publisher.py',[CONFIG/'CAR/static_transforms.yaml'])
    add('imu_bias_corrector','stack_master','imu_bias_corrector_node.py',[vehicle])
    add('map_server','nav2_map_server','map_server',params=[
        'yaml_filename:='+str(SHARE/'maps'/MAP/(MAP+'.yaml')),'topic_name:=map'])
    add('lifecycle_manager_localization','nav2_lifecycle_manager','lifecycle_manager',
        params=['autostart:=true',"node_names:=['map_server']"])
    add('particle_filter','particle_filter','particle_filter',[CONFIG/'pf.yaml',vehicle])
    add('ekf_localization','robot_localization','ekf_node',[CONFIG/'ekf_pf.yaml'],
        remaps=['odometry/filtered:=/car_state/odom'])
    add('vesc_to_odom_node','vesc_ackermann','vesc_to_odom_node',[vehicle],
        ['publish_tf:=true'],vesc=True)
    add('ackermann_to_vesc_node','vesc_ackermann','ackermann_to_vesc_node',[vehicle],vesc=True)
    add('vesc_driver_node','vesc_driver','vesc_driver_node',[vehicle],vesc=True)
    return result


class Watch:
    def __init__(self, node, limit):
        self.node = node
        self.hand = Handset(limit)
        self.stamps = {}
        self.msg = {}
        self.graph = False
        self.ttc = EStop(node)
        self.started = time.monotonic()
        self.sent = 0.
        self.peak = 0.
        self.pub = node.create_publisher(AckermannDriveStamped, MUX, 1)
        topics = {CORE:VescStateStamped, IMU:Imu, '/scan':LaserScan, '/joy':Joy,
                  PF:Odometry, EKF:Odometry, WHEEL:Odometry, ECHO:Float64, MOTOR:Float64,
                  BRAKE:Float64}
        for topic, kind in topics.items():
            node.create_subscription(kind, topic, lambda m, k=topic: self.receive(k, m),
                                     qos_profile_sensor_data)

    def receive(self, topic, msg):
        t = time.monotonic()
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp
            age = (self.node.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)*1e-9
            if not -.005 <= age < (.1 if topic == '/joy' else .2):
                self.stamps.pop(topic, None)
                if self.hand.phase != 'WAIT':
                    self.hand.stop('오래된 입력 '+topic)
                return
        self.msg[topic] = msg
        self.stamps[topic] = t
        if topic == CORE:
            s = msg.state
            self.peak = max(self.peak, abs(s.current_motor))
            if s.fault_code or not abs(s.current_motor) < 50:
                self.hand.stop('VESC 고장 또는 모터 전류 50 A 이상')
            elif not -.08 <= s.speed/4614 <= self.hand.limit + .15:
                self.hand.stop('회전수 범위 초과')
            elif (self.hand.phase == 'RUN' and self.hand.speed > .5 and
                  abs(s.speed) < 461 and abs(s.current_motor) > 20):
                self.hand.stop('전진 명령 중 저회전 및 전류 상승')
        elif topic == BRAKE and self.hand.phase == 'RUN' and msg.data > 0:
            self.hand.stop('예상하지 않은 제동 명령')
        elif topic == '/joy':
            self.hand.pad(t, msg.axes, msg.buttons, True, self.healthy(t), self.stationary(t))

    def stationary(self, t):
        return (t-self.stamps.get(CORE, -math.inf) < .1 and
                abs(self.msg[CORE].state.speed) < 100 and
                t-self.stamps.get(WHEEL, -math.inf) < .1 and
                abs(self.msg[WHEEL].twist.twist.linear.x) < .03)

    def healthy(self, t):
        if not self.graph:
            return False
        for topic in (CORE, IMU, WHEEL, ECHO, MOTOR, PF, EKF, '/scan', '/joy'):
            if t-self.stamps.get(topic, -math.inf) >= (.2 if topic in (PF, EKF, '/scan') else .1):
                return False
        scan = self.msg['/scan']
        center = len(scan.ranges)//2
        return (len(scan.ranges) > 100 and math.isfinite(scan.angle_increment)
                and scan.angle_increment > 0
                and any(scan.range_min < x < scan.range_max for x in scan.ranges[center-35:center+36])
                and all(math.isfinite(x) for x in (self.msg[IMU].angular_velocity.z,
                    self.msg[WHEEL].twist.twist.linear.x, self.msg[MOTOR].data, self.msg[ECHO].data)))

    def check_graph(self):
        self.graph = (all(self.node.count_publishers(k) == 1 for k in WATCH)
                      and all(any('rosbag2_recorder' in sub.node_name
                                  for sub in self.node.get_subscriptions_info_by_topic(k))
                              for k in WATCH))

    def send(self, t):
        if self.hand.phase not in ('WAIT','STOP') and not self.healthy(t):
            self.hand.stop('센서 또는 기록 연결 이상')
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.node.get_clock().now().to_msg()
        cmd.drive.speed, cmd.drive.steering_angle = self.hand.output(t)
        if cmd.drive.speed > 0:
            self.ttc.should_stop(self.msg['/scan'], self.msg[WHEEL], cmd)
            if cmd.drive.speed <= 0:
                self.hand.stop('전방 TTC 정지')
                cmd.drive.steering_angle = 0.
        self.pub.publish(cmd)
        self.sent = t


def supervise(w, recorder, path, interrupted, children):
    h = w.hand
    last = None
    next_check = 0.
    try:
        while h.phase != 'STOP':
            rclpy.spin_once(w.node, timeout_sec=.003)
            t = time.monotonic()
            dead = next((k for k,p in children.items() if p.poll() is not None), None)
            if dead or interrupted() or recorder.poll() is not None:
                h.stop(dead or interrupted() or '녹화 프로세스 중단')
            if t >= next_check:
                if shutil.disk_usage(path).free < 1024**3:
                    h.stop('저장 공간 부족')
                w.check_graph()
                next_check = t+.25
            if h.phase == 'WAIT' and t-w.started > 45:
                missing = [k for k in WATCH if k not in w.stamps or w.node.count_publishers(k)!=1]
                h.stop(f'준비 시간 초과. 센서, 기록기, 패드 중립 확인 {missing}')
            if t-w.sent >= .018:
                w.send(time.monotonic())
            if h.phase != last:
                print(h.phase, {'WAIT':'센서와 녹화 연결 확인 중. 패드 중립',
                   'READY':'스틱 중립에서 LB를 누른 채 대기',
                   'LB':'LB를 유지하면서 LT를 깊게 눌러야 전진',
                   'RUN':'수동 구동. LB 또는 LT를 놓으면 종료'}.get(h.phase, '정지 요청'))
                last = h.phase
    finally:
        h.stop('감시 종료')
        print('정지 요청', h.reason, '물리 정지 확인 필요')
        start = still = time.monotonic()
        confirmed = False
        while time.monotonic()-start < 5:
            t = time.monotonic()
            if t-w.sent >= .018:
                w.send(t)
            rclpy.spin_once(w.node, timeout_sec=.004)
            if not w.stationary(t) or t-w.stamps.get(MOTOR,-math.inf) > .1 or w.msg[MOTOR].data != 0:
                still = t
            if t-still > 1.5:
                confirmed = True
                break
        if not confirmed:
            print('경고! 정지 신호 미확인. 현장에서 물리 비상정지 사용')
    return dict(reason=h.reason, peak_motor_A=w.peak, stopped_telemetry=confirmed,
                held=h.start is not None, command_limit_mps=h.limit)


def close_children(children):
    alive = [p for p in children.values() if p.poll() is None]
    for p in alive:
        p.send_signal(signal.SIGINT)
    until = time.monotonic()+4
    for p in alive:
        try:
            p.wait(timeout=max(0.,until-time.monotonic()))
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def main():
    from .__main__ import process
    parser = argparse.ArgumentParser()
    parser.add_argument('level',type=int,choices=range(4))
    parser.add_argument('role',choices=ROLES)
    args = parser.parse_args()
    if (os.environ.get('ROS_DOMAIN_ID')!='69' or
            'manual_record_' not in os.environ.get('CYCLONEDDS_URI','') or not sys.stdin.isatty()):
        raise ValueError('차량 NUC 대화형 터미널에서 ./lsh manual-record 사용')
    limit = LIMITS[args.level]
    cfg = session_config(limit)
    if (not PORT.exists() or not (SHARE/'maps'/MAP/(MAP+'.yaml')).is_file() or
            Path('/sys/class/input/js0/device/name').read_text().strip() != 'Logitech Gamepad F710'
            or subprocess.run(['fuser', str(PORT), '/dev/input/js0', '/dev/input/event10']).returncode != 1):
        raise ValueError('장치 누락 또는 다른 주행/패드 프로세스 사용 중')
    print(f'실차 F710 수동 {limit:.1f} m/s. 시작하면 조향이 중앙으로 이동할 수 있습니다.')
    print('구동계·전류 이상 원인 점검, 독립 비상정지, 패드 해제·통신 단절 정지 시험 필요.')
    print('첫 시험은 차체를 고정하고 바퀴를 지면에서 띄운 상태의 0단 진단만 사용하세요.')
    if input('현장 점검 완료 후 선택 속도 입력 (예: 0.8), 취소는 Enter > ').strip()!=f'{limit:.1f}':
        return
    args.label = f'manual{args.level}_{args.role}'
    args.map, args.duration, args.notes = MAP, None, 'F710 LB + LT, manual only'
    args.speed_plan = dict(level=args.level,target_mps=limit,role=args.role)
    args.run_config = dict(speed_max=limit*4614.,speed_min=0.)
    def run(recorder, path, interrupted):
        vehicle = path/'vehicle.yaml'
        vehicle.write_text(yaml.safe_dump(cfg))
        cmds = commands(vehicle)
        children = {}
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('manual_capture')
        try:
            w = Watch(node,limit)
            for name, cmd in cmds.items():
                if interrupted() or recorder.poll() is not None:
                    w.hand.stop('시작 취소')
                    break
                with (path/(name+'.log')).open('wb') as log:
                    children[name] = subprocess.Popen(cmd, stdout=log, stderr=log, start_new_session=True)
            return supervise(w,recorder,path,interrupted,children)
        finally:
            close_children(children)
            node.destroy_node()
            rclpy.shutdown()
    path = record(args, during=run)
    process('analyze',path)


if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError,RuntimeError,EOFError) as e:
        sys.exit(f'실행 중단 {e}')
