"""Read only the two required members of ETH's 3.5 GB experimental archive."""
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import zlib

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree
import yaml

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT/'build/paper'
ARCHIVE = 'https://www.research-collection.ethz.ch/server/api/core/bitstreams/e9984fea-42d3-4ebd-9834-ed99fe6a9342/content'
# Raw DEFLATE byte ranges in the archived ZIP (doi:10.3929/ethz-b-000707631).
FILES = {
    'DEMO_TRACK.yaml': (2906875033, 2906987298, 916638,
                        '4db4f369fb9c662cc24f966451cf7537424024bb7273db2a1473c357c3d229a3'),
    '12-41-50-cond.bag': (856283691, 866186381, 45153663,
                         'cc11848ee7c61e91e1842e4f32558b669b34eb78aa17acb26e3e09c9fbcfd0a8'),
}


def eth_file(name):
    start, end, size, digest = FILES[name]
    path = WORK/('eth_'+name)
    if path.exists():
        raw = path.read_bytes()
    else:
        blob = subprocess.check_output([
            'curl', '-fsSL', '--retry', '2', '--connect-timeout', '10', '--max-time', '90',
            '--range', f'{start}-{end}', '--max-filesize', str(end-start+1), ARCHIVE,
        ])
        raw = zlib.decompressobj(-15).decompress(blob, size+1)
    if len(raw) != size or sha256(raw).hexdigest() != digest:
        raise IOError(f'ETH data checksum mismatch: {name}')
    if not path.exists():
        path.write_bytes(raw)
    return path


class Track:
    def __init__(self, name, car_width):
        if name == 'eth':
            data = yaml.load(eth_file('DEMO_TRACK.yaml').read_bytes(), Loader=yaml.CSafeLoader)['track']
            points = np.column_stack([data['xCoords'], data['yCoords']])
            # CRS stores the same loop twice.
            points = points[:np.flatnonzero(np.linalg.norm(points[1:]-points[0], axis=1)<1e-6)[0]+1]
            half_width = data['width_of_track']/2
        else:
            path = ROOT/'racing_stack/stack_master/maps'/name/'global_waypoints.json'
            w = json.loads(path.read_text())['centerline_waypoints']['wpnts']
            points = np.array([[p['x_m'], p['y_m']] for p in w])
            half_width = min(min(p['d_left'], p['d_right']) for p in w)
        self.clearance = half_width - car_width/2
        # Keep the CRS racing corridor even on a wider test map.
        self.limit = min(.46/2-car_width/2, self.clearance) - .01
        points = np.vstack([points, points[0]])
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        self.length = s[-1]
        self.xy = CubicSpline(s, points, bc_type='periodic')
        self.grid = np.arange(0., self.length, .001)
        self.tree = cKDTree(self.xy(self.grid))

    def reference(self, theta):
        s = theta % self.length
        tangent = self.xy(s, 1)
        return np.column_stack((self.xy(s), np.arctan2(tangent[:, 1], tangent[:, 0]), theta))

    def measure(self, states):
        distances, idx = self.tree.query(states[:, :2])
        # Measure completed laps independently of the optimizer's progress.
        s = np.unwrap(self.grid[idx], period=self.length)
        return distances, (s[-1]-s[0])/self.length


def observations():
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    measured, commands = [], []
    with Reader(eth_file('12-41-50-cond.bag')) as bag:
        for c in bag.connections:
            if c.topic not in ('/SABRINA/control_input', '/SABRINA/republisher_node/gt_state'):
                continue
            store.register(get_types_from_msg(c.msgdef.data, c.msgtype))
            for _, ns, raw in bag.messages([c]):
                msg = store.deserialize_ros1(raw, c.msgtype)
                t = (ns-bag.start_time)*1.e-9
                if c.topic.endswith('gt_state'):
                    measured.append((t, msg.vx_b, msg.vy_b, msg.dyaw))
                else:
                    commands.append((t, msg.torque, msg.steer))
    return np.asarray(measured), np.asarray(commands)


def samples(step, dt):
    # Input header timestamps are zero. Compare a held command against interpolated
    # body velocities on the common bag reception clock, with no look-ahead features.
    obs, cmd = observations()
    t = cmd[:-1, 0]
    start = np.searchsorted(obs[:, 0], t)-1
    end = np.searchsorted(obs[:, 0], t+dt)
    valid = (start >= 0) & (end < len(obs)) & (np.abs(np.diff(cmd[:, 0])-dt) < .005)
    bad = np.r_[0, np.cumsum(np.diff(obs[:, 0]) > .012)]
    valid &= bad[start.clip(0)] == bad[end.clip(max=len(obs)-1)]
    def interp(times):
        return np.column_stack([np.interp(times, obs[:, 0], series) for series in obs[:, 1:].T])
    features = np.column_stack((interp(t), cmd[:-1, 1:]))
    valid &= (features[:, 0] > .3) & np.isfinite(features).all(axis=1)
    features = features[valid]
    x = np.zeros((9, len(features)))
    x[3:8] = features.T
    nominal = np.asarray(step(x, np.zeros((3, len(features)))))[3:6].T
    return features, interp(t[valid]+dt)-nominal


def train(gp, step, dt):
    x, y = samples(step, dt)
    if len(x) < 450:
        raise ValueError(f'Not enough matched samples: {len(x)}')
    gp.fit(x[:400], y[:400])
    query = np.zeros((len(x)-400, 12))
    query[:, 3:8] = x[400:]
    pred, _ = gp.value_and_jacobian(query)
    def rmse(err):
        return np.sqrt(np.mean(err**2, axis=0)).tolist()
    return dict(source='ETH 12-41-50-cond.bag', train=400, test=len(query),
                rmse_before=rmse(y[400:]), rmse_after=rmse(y[400:]-pred))
