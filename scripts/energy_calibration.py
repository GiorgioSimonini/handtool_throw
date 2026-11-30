#!/usr/bin/env python3
"""Horizontal launch energy E0 of each ball, from the landings of a calibration session.

For every throw of configs/energy_calibration.yaml the launch speed is the drag-free one
that covers the measured distance: the ball leaves the tube tip along the tube, at its
pitch, and lands with its centre one radius above the floor. E = 1/2 m v^2, averaged per
ball and pose. The planner model is E(theta) = E0 + c*m*g*sin(theta), c being
optimization/energy_pitch_coeff of handtool_params.yaml, so each pose gives
E0 = E - c*m*g*sin(theta), averaged over the poses.

With two or more pitches the session also fits c, printed as a check only: c is changed
by hand in handtool_params.yaml, and the calibration is run again.

  ./energy_calibration.py                          # the tilting session
  ./energy_calibration.py --cal my_session.yaml
"""
import argparse
import os

import numpy as np
import yaml

CONFIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'configs')


def tube_pitch(q):
    """[rad] elevation of the x axis of the quaternion [x, y, z, w]: the tube pitch."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    axis = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)])
    return float(np.arctan2(axis[2], np.hypot(axis[0], axis[1])))


def landing(v, h, theta, g):
    """[m] horizontal distance of a drag-free throw at v, theta, falling by h."""
    return v * np.cos(theta) / g * (v * np.sin(theta) + np.sqrt(v ** 2 * np.sin(theta) ** 2 + 2 * g * h))


def throws(cal, g):
    """One entry per ball and pose: pitch, distances, drop to the landing and energies."""
    base_x, base_z = cal['base_in_floor']
    out = []
    for conf in cal['configurations']:
        pos = conf['pose']['position']
        theta = tube_pitch(conf['pose']['orientation'])
        for name, land in conf['landings'].items():
            ball = cal['balls'][name]
            dist = land['tiles'] * cal['tile'] + np.asarray(land['mm'], float) / 1000.0 - (base_x + pos[0])
            h = base_z + pos[2] - ball['diameter'] / 2.0
            # v from the distance: x = v cos t, -h = x tan(theta) - g x^2 / (2 v^2 cos^2)
            v = np.sqrt(g * dist ** 2 / (2 * np.cos(theta) ** 2 * (dist * np.tan(theta) + h)))
            out.append({'conf': conf['name'], 'ball': name, 'mass': ball['mass'],
                        'radius': ball['diameter'] / 2.0, 'theta': theta, 'dist': dist,
                        'h': h, 'energy': 0.5 * ball['mass'] * v ** 2})
    return out


def horizontal_energies(cal, c, g=9.81):
    """{ball: (mass, radius, E0)} with the pitch coefficient c [m]."""
    out = {}
    for t in throws(cal, g):
        out.setdefault(t['ball'], (t['mass'], t['radius'], []))[2].append(
            t['energy'].mean() - c * t['mass'] * g * np.sin(t['theta']))
    return {b: (m, r, float(np.mean(e0))) for b, (m, r, e0) in out.items()}


def fit_c(data, balls, g):
    """Least squares of the mean energies on [E0 of each ball, c]."""
    A = np.array([[t['ball'] == b for b in balls] + [t['mass'] * g * np.sin(t['theta'])]
                  for t in data], float)
    x = np.linalg.lstsq(A, np.array([t['energy'].mean() for t in data]), rcond=None)[0]
    return {b: x[i] for i, b in enumerate(balls)}, float(x[-1])


def range_misses(data, e0, c, g):
    """[mm] predicted minus measured mean distance, per ball and pose."""
    out = []
    for t in data:
        e = e0[t['ball']] + c * t['mass'] * g * np.sin(t['theta'])
        out.append(1000 * (landing(np.sqrt(2 * e / t['mass']), t['h'], t['theta'], g) - t['dist'].mean()))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cal', default=os.path.join(CONFIGS, 'energy_calibration.yaml'))
    ap.add_argument('--params', default=os.path.join(CONFIGS, 'handtool_params.yaml'))
    args = ap.parse_args()

    with open(args.cal) as fh:
        cal = yaml.safe_load(fh)
    with open(args.params) as fh:
        opt = yaml.safe_load(fh)['optimization']
    g, c = float(opt.get('g', 9.81)), float(opt['energy_pitch_coeff'])
    data = throws(cal, g)
    balls = list(cal['balls'])
    print('%s: valve %s us, pressure %s bar' % (os.path.basename(args.cal), cal.get('valve_us'),
                                                  cal.get('pressure')))

    print('\n%-8s %-8s %7s %15s %16s %9s' % ('pose', 'ball', 'pitch', 'distance [mm]', 'energy [J]', 'E0 [J]'))
    for t in data:
        print('%-8s %-8s %7.2f %8.0f +- %3.0f %8.3f +- %.3f %9.3f'
              % (t['conf'], t['ball'], np.rad2deg(t['theta']), 1000 * t['dist'].mean(),
                 1000 * t['dist'].std(), t['energy'].mean(), t['energy'].std(),
                 t['energy'].mean() - c * t['mass'] * g * np.sin(t['theta'])))

    e0 = {b: v[2] for b, v in horizontal_energies(cal, c, g).items()}
    print('\nwith energy_pitch_coeff %.3f m of %s, misses of the mean distance [mm]:'
          % (c, os.path.basename(args.params)))
    print('  ' + '  '.join('%s %s %+.0f' % (t['conf'], t['ball'], m)
                           for t, m in zip(data, range_misses(data, e0, c, g))))

    if len({round(np.rad2deg(t['theta'])) for t in data}) > 1:
        e0_fit, c_fit = fit_c(data, balls, g)
        print('\ncheck, c fitted on this session: %.3f m, E0 %s, misses [mm]:'
              % (c_fit, ' '.join('%s %.3f' % (b, e0_fit[b]) for b in balls)))
        print('  ' + '  '.join('%s %s %+.0f' % (t['conf'], t['ball'], m)
                               for t, m in zip(data, range_misses(data, e0_fit, c_fit, g))))

    print('\nobject energies (E0) for the objects yaml:')
    for b in balls:
        print('  %s: energy: %.3f   # mass %.3f kg' % (b, e0[b], cal['balls'][b]['mass']))


if __name__ == '__main__':
    main()
