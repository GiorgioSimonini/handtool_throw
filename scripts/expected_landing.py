#!/usr/bin/env python3
"""Where a ball should land from the current tube pose, to tune the compressor.

Reads the tube tip pose on /backstepping_controller/franka_pose and prints, once a second,
the floor point the ball reaches with its reference energy: E0 of the reference
calibration session (configs/energy_calibration.yaml, via energy_calibration.py) and
E = E0 + c*m*g*sin(pitch), c being optimization/energy_pitch_coeff of handtool_params.yaml.
Throw a few times and regulate the compressor until the balls land there: the planner then
holds again.

Same model as the calibration: drag free, the ball leaves the tube tip along the tube, the
landing is where its centre is one radius above the floor.

  rosrun handtool_throw expected_landing.py                       # ball7cm, base frame only
  rosrun handtool_throw expected_landing.py --floor 0.100 0.310   # also in the floor tiles
"""
import argparse
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import energy_calibration as ec

CONFIGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'configs')


def landing_point(pos, quat, m, radius, e0, c, g, base_height):
    """[m] landing x, y in the base frame, energy [J] and pitch [rad] of a throw from pos, quat."""
    x, y, z, w = np.asarray(quat, float) / np.linalg.norm(quat)
    axis = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)])
    axis /= np.linalg.norm(axis)
    e = e0 + c * m * g * axis[2]                # axis[2] is the sine of the pitch
    vel = np.sqrt(2.0 * max(e, 0.0) / m) * axis
    drop = pos[2] - (-base_height + radius)     # tip over the landing height of the centre
    t = (vel[2] + np.sqrt(vel[2] ** 2 + 2 * g * drop)) / g
    return np.asarray(pos[:2], float) + vel[:2] * t, e, np.arcsin(axis[2])


def tiles(d, tile):
    """'7b + 85 mm': a floor coordinate in whole tiles plus millimetres."""
    n = int(np.floor(d / tile))
    return '%db + %3.0f mm' % (n, 1000 * (d - n * tile))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ball', default='ball7cm', help='a ball of the reference calibration')
    ap.add_argument('--cal', default=os.path.join(CONFIGS, 'energy_calibration.yaml'),
                    help='reference calibration session, the energies to reproduce')
    ap.add_argument('--params', default=os.path.join(CONFIGS, 'handtool_params.yaml'))
    ap.add_argument('--base-height', type=float, default=0.935, help='[m] base over the floor')
    ap.add_argument('--floor', type=float, nargs=2, default=None, metavar=('X', 'Y'),
                    help='[m] robot base in the floor frame (axes parallel): also print the '
                         'landing in floor tiles')
    ap.add_argument('--tile', type=float, default=0.5, help='[m] floor tile')
    ap.add_argument('--topic', default='/backstepping_controller/franka_pose')
    args = ap.parse_args(rospy_myargv())

    with open(args.cal) as fh:
        cal = yaml.safe_load(fh)
    with open(args.params) as fh:
        opt = yaml.safe_load(fh)['optimization']
    g, c = float(opt.get('g', 9.81)), float(opt['energy_pitch_coeff'])
    balls = ec.horizontal_energies(cal, c, g)
    if args.ball not in balls:
        raise SystemExit('%s is not in %s, the balls are %s' % (args.ball, args.cal, list(balls)))
    m, radius, e0 = balls[args.ball]

    import rospy
    from geometry_msgs.msg import PoseStamped
    rospy.init_node('expected_landing', anonymous=True)
    rospy.loginfo('%s: %.3f kg, E0 %.3f J (%s), c %.3f m, base %.3f m over the floor',
                  args.ball, m, e0, os.path.basename(args.cal), c, args.base_height)
    rate = rospy.Rate(1.0)
    while not rospy.is_shutdown():
        try:
            msg = rospy.wait_for_message(args.topic, PoseStamped, timeout=2.0)
        except rospy.ROSException:
            rospy.logwarn('no pose on %s', args.topic)
            continue
        p, q = msg.pose.position, msg.pose.orientation
        pos = np.array([p.x, p.y, p.z])
        xy, e, pitch = landing_point(pos, [q.x, q.y, q.z, q.w], m, radius, e0, c, g, args.base_height)
        line = ('pitch %5.1f deg, E %.3f J -> landing base [%.3f, %.3f] m, %.3f m from the tip'
                % (np.rad2deg(pitch), e, xy[0], xy[1], np.linalg.norm(xy - pos[:2])))
        if args.floor is not None:
            f = xy + np.asarray(args.floor)
            line += ' | floor x %s, y %s' % (tiles(f[0], args.tile), tiles(f[1], args.tile))
        print(line, flush=True)
        rate.sleep()


def rospy_myargv():
    """The command line without the ROS remappings roslaunch/rosrun may append."""
    try:
        import rospy
        return rospy.myargv()[1:]
    except ImportError:
        return sys.argv[1:]


if __name__ == '__main__':
    main()
