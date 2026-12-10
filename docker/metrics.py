#!/usr/bin/env python3
"""Exploration metrics recorder (sim time): travelled distance from /state_estimation,
explored area from the 2-D map projected by octomap_server (/map: known-free cells and
all known cells x resolution^2), elapsed time. Prints a progress line every 30 s and a
final summary when it receives SIGINT/SIGTERM or the /demo/stop flag."""
import math, sys, signal, time, rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Float32

st = dict(dist=0.0, last=None, free=0.0, known=0.0, t0=None, runtime=[], hist=[])

def odom(m):
    p = m.pose.pose.position
    if st['t0'] is None:
        st['t0'] = rospy.get_time()
    if st['last'] is not None:
        d = math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        if d < 1.0:
            st['dist'] += d
    st['last'] = (p.x, p.y)

def gmap(m):
    r2 = m.info.resolution ** 2
    free = sum(1 for v in m.data if v == 0)
    known = sum(1 for v in m.data if v >= 0)
    st['free'], st['known'] = free * r2, known * r2
    if st['t0'] is not None:
        st['hist'].append((rospy.get_time() - st['t0'], st['dist'], st['known']))

def rt(m):
    st['runtime'].append(m.data)

def summary(tag):
    el = rospy.get_time() - (st['t0'] or rospy.get_time())
    rt_ms = 1000 * sum(st['runtime']) / len(st['runtime']) if st['runtime'] else float('nan')
    rate = st['known'] / st['dist'] if st['dist'] > 0 else 0
    print('[metrics] %s t=%.1fs dist=%.1fm free_area=%.1fm2 known_area=%.1fm2 rate=%.2fm2/m '
          'planner_iter=%.1fms' % (tag, el, st['dist'], st['free'], st['known'], rate, rt_ms),
          flush=True)
    if tag == 'FINAL' and st['hist']:
        # time / distance at which the known area first reached 95% and 99% of its final value
        for frac in (0.95, 0.99):
            t, d, a = next(h for h in st['hist'] if h[2] >= frac * st['known'])
            print('[metrics] reached %d%% of final known area at t=%.1fs dist=%.1fm (area %.1fm2)'
                  % (round(frac * 100), t, d, a), flush=True)

rospy.init_node('metrics', disable_signals=True)
rospy.Subscriber('/state_estimation', Odometry, odom, queue_size=50)
rospy.Subscriber('/map', OccupancyGrid, gmap, queue_size=1)
rospy.Subscriber('/runtime', Float32, rt, queue_size=50)
stop = [False]
def handler(*_):
    stop[0] = True
signal.signal(signal.SIGINT, handler)
signal.signal(signal.SIGTERM, handler)
last = 0
while not stop[0]:
    time.sleep(0.5)
    if st['t0'] is not None:
        with open('/tmp/metrics_elapsed', 'w') as f:
            f.write('%.1f\n' % (rospy.get_time() - st['t0']))
    if st['t0'] is not None and rospy.get_time() - last >= 30:
        last = rospy.get_time()
        summary('progress')
summary('FINAL')
rospy.signal_shutdown('done')
