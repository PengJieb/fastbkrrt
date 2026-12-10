#!/usr/bin/env python3
"""Drive a kinematic car-like robot with the FastBKRRT local plans inside move_base.

The upstream plugin only *plans* (publishes /lcplan) and forwards cmd_vel from an
external tracker topic (/smart/cmd_vel2), so this script plays that tracker:
it follows the latest /lcplan with pure pursuit (bicycle model), integrates odometry,
and publishes odom->base_link TF + /odom. Prints [demo] RESULT at the end."""
import math, rospy, tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path

GOAL = (17.0, 15.0)
rospy.init_node('nav_check')
pose = [3.0, 5.0, 0.0]
grid = {}
def on_map(m):
    grid['m'] = m
from nav_msgs.msg import OccupancyGrid
rospy.Subscriber('/map', OccupancyGrid, on_map)
collisions = [0]
def occupied(x, y):
    m = grid.get('m')
    if m is None: return False
    i = int((x - m.info.origin.position.x) / m.info.resolution); j = int((y - m.info.origin.position.y) / m.info.resolution)
    if i < 0 or j < 0 or i >= m.info.width or j >= m.info.height: return True
    return m.data[j * m.info.width + i] > 50
plan, nplans = [], [0]
def on_plan(m):
    if m.poses:
        nplans[0] += 1
        plan[:] = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
rospy.Subscriber('/lcplan', Path, on_plan)
odom_pub = rospy.Publisher('/odom', Odometry, queue_size=1)
cmd_pub = rospy.Publisher('/smart/cmd_vel2', Twist, queue_size=1)
goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1, latch=True)
br = tf2_ros.TransformBroadcaster()
L, v, dt, Ld = 0.5, 0.5, 0.05, 0.8
min_r = float('inf')

def publish(t):
    tr = TransformStamped(); tr.header.stamp = t; tr.header.frame_id = 'odom'; tr.child_frame_id = 'base_link'
    tr.transform.translation.x, tr.transform.translation.y = pose[0], pose[1]
    tr.transform.rotation.z, tr.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    br.sendTransform(tr)
    o = Odometry(); o.header.stamp = t; o.header.frame_id = 'odom'; o.child_frame_id = 'base_link'
    o.pose.pose.position.x, o.pose.pose.position.y = pose[0], pose[1]
    o.pose.pose.orientation = tr.transform.rotation
    odom_pub.publish(o)

rate = rospy.Rate(1 / dt)
t_end = rospy.Time.now() + rospy.Duration(240)
for _ in range(40):  # let move_base come up with TF available
    publish(rospy.Time.now()); rate.sleep()
rospy.sleep(5.0)
g = PoseStamped(); g.header.frame_id = 'map'; g.header.stamp = rospy.Time.now()
g.pose.position.x, g.pose.position.y = GOAL; g.pose.orientation.w = 1.0
goal_pub.publish(g)
rospy.loginfo('[nav] goal sent: (%.1f, %.1f) from (%.1f, %.1f)', GOAL[0], GOAL[1], pose[0], pose[1])
reached, last_log = False, rospy.Time.now()
while not rospy.is_shutdown() and rospy.Time.now() < t_end:
    if math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1]) < 0.5:
        reached = True; break
    if plan:
        # pure pursuit on the latest FastBKRRT local plan
        tgt = None
        for (x, y) in plan:
            if math.hypot(x - pose[0], y - pose[1]) >= Ld:
                dx, dy = x - pose[0], y - pose[1]
                if math.cos(pose[2]) * dx + math.sin(pose[2]) * dy > 0:
                    tgt = (x, y); break
        if tgt is None: tgt = plan[-1]
        dx, dy = tgt[0] - pose[0], tgt[1] - pose[1]
        a = math.atan2(dy, dx) - pose[2]
        a = math.atan2(math.sin(a), math.cos(a))
        delta = max(-0.6, min(0.6, math.atan2(2 * L * math.sin(a), max(math.hypot(dx, dy), 1e-3))))
        w = v * math.tan(delta) / L
        if abs(w) > 1e-6: min_r = min(min_r, v / abs(w))
        pose[0] += v * math.cos(pose[2]) * dt; pose[1] += v * math.sin(pose[2]) * dt; pose[2] += w * dt
        if occupied(pose[0], pose[1]): collisions[0] += 1
        tw = Twist(); tw.linear.x = v; tw.angular.z = w; cmd_pub.publish(tw)
    publish(rospy.Time.now())
    if (rospy.Time.now() - last_log).to_sec() > 5:
        rospy.loginfo('[nav] pose (%.2f, %.2f, %.2f), local plans received: %d', pose[0], pose[1], pose[2], nplans[0])
        last_log = rospy.Time.now()
    rate.sleep()
d = math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1])
print('[nav] final pose (%.2f, %.2f), distance to goal %.2f m, FastBKRRT local plans: %d, min turning radius commanded %.2f m, steps in collision %d'
      % (pose[0], pose[1], d, nplans[0], min_r, collisions[0]), flush=True)
print('[demo] NAV RESULT: %s' % ('PASS' if reached and nplans[0] > 0 and collisions[0] == 0 else 'FAIL'), flush=True)
