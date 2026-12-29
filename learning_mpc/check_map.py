"""Static JSND CAR pose sweep. Independent snapshots, not a lap simulation."""
from collections import Counter
import json
from types import SimpleNamespace

import future_fstrings
import numpy as np
from PIL import Image
import yaml

future_fstrings.register()
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.reference import RacingLine
from jsnd_mpc.vehicle import load_vehicle
from .car_control import PaperControl
from .data import ROOT


def main():
    directory = ROOT/'racing_stack/stack_master/maps/12_29_3'
    bounds = yaml.safe_load((directory/'12_29_3.yaml').read_text())
    pixels = np.asarray(Image.open(directory/'12_29_3.png').convert('L'))[::-1]/255.
    occupancy = pixels if bounds['negate'] else 1.-pixels
    grid = RecoveryMap(np.asarray(bounds['origin'][:2]), bounds['resolution'],
                       occupancy >= bounds['free_thresh'])
    track = json.loads((directory/'global_waypoints.json').read_text())['global_traj_wpnts_iqp']['wpnts']
    points = [SimpleNamespace(**p) for p in track]
    line = RacingLine(points)
    points = points[:len(line.data)]
    p = load_vehicle('jsnd_car')
    control = PaperControl(p, hardware=True)
    stats = {}
    for speed in (0., .65, 1.2):
        counts = Counter()
        times = []
        for i, point in enumerate(points):
            curve = point.kappa_radpm
            yaw_rate = speed*curve
            delta = np.clip(np.arctan(curve*p.wheelbase), -.29, .29) if speed else 0.
            z = np.array([point.x_m, point.y_m, point.psi_rad, speed, yaw_rate*p.lr, yaw_rate, delta])
            behavior = SimpleNamespace(state='GB_TRACK', local_wpnts=(points[i:]+points[:i])[:32])
            control.reset()
            try:
                result = control.run(z, behavior, None, line.length, grid, line)
            except Exception as exc:
                counts[str(exc)] += 1
                continue
            assert 0 < result['speed'] <= control.target_max
            assert abs(result['steer']) <= control.cfg['steer_max']
            times.append(result['solve_ms'])
        stats[speed] = dict(poses=len(points), feasible=len(times), stops=counts,
                            p99_ms=float(np.percentile(times, 99)) if times else None)
        print(speed, stats[speed])
    out = ROOT/'log/paper/car_pose_check.json'
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(stats, indent=2)+'\n')
    if any(not row['feasible'] for row in stats.values()):
        raise RuntimeError('No feasible poses for one or more speeds')


if __name__ == '__main__':
    main()
