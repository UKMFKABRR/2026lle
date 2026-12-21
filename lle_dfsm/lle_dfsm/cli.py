"""Bayesian selection of gain and boundary-layer ranges (paper Algorithm 1).

  model backend (no ROS): the paper's identified joint models, reproduces Table 5
      ros2 run lle_dfsm bo_range_search --backend model
  gazebo backend: trials of the DFSM controller in Gazebo (start dfsm_sim.launch.py first)
      ros2 run lle_dfsm bo_range_search --backend gazebo --evaluate
"""
import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import yaml

from . import params as P
from .bayes_range import BayesianRangeSearch, exhaustive

# Paper ratio E0 / RMSE at (8 V, 200 deg/s^2) on the training trial; used to transfer the
# paper's error limits to a different plant (Gazebo) when no limits are given.
E0_RATIO = {'hip': 0.0467794 / 0.013263519668445639, 'knee': 0.0724734 / 0.02951057737587761}


def _yaml_ranges(ranges, extra=None):
    params = {f'ranges_{j}': [float(v) for v in r] for j, r in ranges.items() if r is not None}
    params.update(extra or {})
    return {'dfsm_controller': {'ros__parameters': params}}


def _write(out_dir, name, ranges, log, extra=None):
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / f'{name}.yaml').write_text(yaml.safe_dump(_yaml_ranges(ranges, extra), sort_keys=False))
    (out_dir / f'{name}.json').write_text(json.dumps(log, indent=2, allow_nan=True))
    print(f'wrote {out_dir / (name + ".yaml")} and {out_dir / (name + ".json")}')


def run_model(args):
    from .simulation import JointTrial
    ranges, log = {}, {}
    for joint in args.joints:
        trial = JointTrial(joint, load='training', seed=1)
        e0 = args.e0[joint] or P.E0[joint]

        def score(k, phi):
            return trial.run(k, phi)['rmse_deg'] / e0

        search = BayesianRangeSearch(P.GAINS, P.LAYERS, budget=args.budget, score_cap=args.score_cap)
        t0 = time.time()
        r = search.run(score)
        ranges[joint] = r
        print(f'{joint}: {len(search.order)} trials ({search.stopping_reason}), ranges {r}, '
              f'best {search.best()}, {time.time() - t0:.1f} s')
        log[joint] = dict(e0=e0, ranges=r, stopping_reason=search.stopping_reason,
                          trials=search.trials())
        if args.exhaustive:
            _, full = exhaustive(score, P.GAINS, P.LAYERS)
            print(f'{joint}: exhaustive grid ranges {full}')
            log[joint]['exhaustive_ranges'] = full
    _write(Path(args.output_dir), 'dfsm_ranges_model', ranges, log)


def run_gazebo(args):
    import rclpy
    from .gazebo_trials import GazeboTrials
    rclpy.init()
    node = GazeboTrials(args.controller)
    try:
        node.wait_for_controller()
        names = {'hip': 'j_hip_r', 'knee': 'j_knee_r'}
        if args.evaluate_ranges:
            # Evaluate saved ranges; the fixed comparator is the (k_max, phi_min) corner.
            cfg = yaml.safe_load(Path(args.evaluate_ranges).read_text())
            params = cfg.get('dfsm_controller', {}).get('ros__parameters', cfg)
            ranges = {j: params[f'ranges_{j}'] for j in ('hip', 'knee')}
            best = {j: (ranges[j][1], ranges[j][2]) for j in ('hip', 'knee')}
            rows = evaluate_gazebo(node, names, ranges, best)
            out = Path(args.output_dir) / 'dfsm_evaluation_gazebo.json'
            out.write_text(json.dumps(dict(ranges=ranges, fixed=best, evaluation=rows), indent=2))
            print(f'wrote {out}')
            return
        corner = (float(P.GAINS[-1]), float(P.LAYERS[0]))
        e0 = dict(args.e0)
        if not all(e0[j] for j in ('hip', 'knee')):
            res = node.run(hip=corner, knee=corner, seed=1, load='training')
            for j in ('hip', 'knee'):
                if not e0[j]:
                    e0[j] = E0_RATIO[j] * res[names[j]]['rmse_deg']
            print(f'calibration at {corner}: E0 hip {e0["hip"]:.5f} deg, knee {e0["knee"]:.5f} deg '
                  f'(paper ratio to the RMSE at this pair)')
        searches = {j: BayesianRangeSearch(P.GAINS, P.LAYERS, budget=args.budget,
                                           score_cap=args.score_cap) for j in args.joints}
        n = 0

        def step(asks):
            nonlocal n
            setting = {j: (asks[j][1], asks[j][2]) if asks.get(j) else corner for j in ('hip', 'knee')}
            res = node.run(hip=setting['hip'], knee=setting['knee'], seed=1, load='training')
            n += 1
            msg = []
            for j, a in asks.items():
                if a is not None:
                    score = res[names[j]]['rmse_deg'] / e0[j]
                    searches[j].tell(score)
                    msg.append(f'{j} ({a[1]:.3f} V, {a[2]:.0f}) -> {score:.3f}')
            print(f'trial {n}: ' + ', '.join(msg), flush=True)

        if args.schedule == 'lockstep':
            # One trial evaluates the next pair of every joint; joints interact in Gazebo.
            while True:
                asks = {j: s.ask() for j, s in searches.items()}
                if all(a is None for a in asks.values()):
                    break
                step(asks)
        else:
            # One joint at a time; the other joint holds the least-error corner pair.
            for j, s in searches.items():
                while (a := s.ask()) is not None:
                    step({j: a})
        ranges = {j: s.ranges() for j, s in searches.items()}
        log = {j: dict(e0=e0[j], ranges=ranges[j], stopping_reason=s.stopping_reason,
                       trials=s.trials()) for j, s in searches.items()}
        for j, s in searches.items():
            print(f'{j}: {len(s.order)} trials ({s.stopping_reason}), ranges {ranges[j]}, best {s.best()}')
        for j, s in searches.items():
            log[j]['best'] = s.best()
        _write(Path(args.output_dir), 'dfsm_ranges_gazebo', ranges, log)
        if args.evaluate and all(ranges.get(j) for j in ('hip', 'knee')):
            best = {j: searches[j].best()[:2] for j in ('hip', 'knee')}
            log['evaluation'] = evaluate_gazebo(node, names, ranges, best)
            _write(Path(args.output_dir), 'dfsm_ranges_gazebo', ranges, log)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def evaluate_gazebo(node, names, ranges, best):
    """Evaluation loads, seed 7: the least-error fixed pair of the search, each scheduler alone
    and DFSM, with the selected ranges (sent with the trial request)."""
    nan = math.nan
    configs = {'fixed': lambda k, p: (k, p), 'gain': lambda k, p: (nan, p),
               'layer': lambda k, p: (k, nan), 'dual': lambda k, p: (nan, nan)}
    rows = {}
    for label, make in configs.items():
        res = node.run(hip=make(*best['hip']), knee=make(*best['knee']), seed=7,
                       load='evaluation', ranges=ranges)
        rows[label] = {j: res[n] for j, n in names.items()}
        print(label, {j: f"RMSE {m['rmse_deg']:.4f} deg, TV {m['tv_V_s']:.1f} V/s"
                      for j, m in rows[label].items()}, flush=True)
    return rows


def print_model(args):
    from .urdf_model import lle_models
    if args.urdf:
        xml = Path(args.urdf).read_text()
    else:
        import subprocess
        from ament_index_python.packages import get_package_share_directory
        xacro = os.path.join(get_package_share_directory('lle'), 'urdf', 'lle.urdf.xacro')
        xml = subprocess.run(['xacro', xacro], check=True, capture_output=True, text=True).stdout
    for joint, m in lle_models(xml, tuple(args.torque_per_volt), args.drive_bandwidth).items():
        print(f'{joint}: J {m["inertia"]:.5f} kg m^2, B {m["damping"]:.4f} N m s/rad, '
              f'K {m["stiffness"]:.4f} N m/rad')
        print(f'    model_{joint}: [{", ".join(f"{v:.5g}" for v in m["model"])}]')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--backend', choices=['model', 'gazebo'], default='model')
    parser.add_argument('--joints', nargs='+', choices=['hip', 'knee'], default=['hip', 'knee'])
    parser.add_argument('--budget', type=int, default=200, help='trials per joint (B)')
    parser.add_argument('--e0-hip', type=float, help='training RMSE limit (deg)')
    parser.add_argument('--e0-knee', type=float, help='training RMSE limit (deg)')
    parser.add_argument('--output-dir', default='.', help='where the ranges YAML and JSON log go')
    parser.add_argument('--exhaustive', action='store_true', help='model backend: verify on all 551 pairs')
    parser.add_argument('--evaluate', action='store_true', help='gazebo backend: evaluation trials after the search')
    parser.add_argument('--controller', default='dfsm_controller')
    parser.add_argument('--evaluate-ranges', metavar='YAML',
                        help='gazebo: only run the evaluation trials for saved ranges')
    parser.add_argument('--schedule', choices=['sequential', 'lockstep'], default='sequential',
                        help='gazebo: search one joint at a time (default) or both in each trial')
    parser.add_argument('--score-cap', type=float,
                        help='fit scores above this value at the value (default: none for the '
                             'model backend, 3 for gazebo)')
    parser.add_argument('--print-model', action='store_true', help='print the drive + URDF joint models and exit')
    parser.add_argument('--urdf', help='URDF file for --print-model (default: xacro of the lle package)')
    parser.add_argument('--torque-per-volt', type=float, nargs=2, default=[0.5, 0.25])
    parser.add_argument('--drive-bandwidth', type=float, default=100.0)
    args = parser.parse_args(argv)
    args.e0 = {'hip': args.e0_hip, 'knee': args.e0_knee}
    if args.score_cap is None and args.backend == 'gazebo':
        args.score_cap = 3.0
    if args.print_model:
        print_model(args)
    elif args.backend == 'model':
        run_model(args)
    else:
        run_gazebo(args)


if __name__ == '__main__':
    main()
