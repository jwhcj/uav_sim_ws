#!/usr/bin/env python3
"""Sample ego-planner's B-spline (what traj_server actually tracks) into a nav_msgs/Path for RViz.
ego's own 'optimal_list' marker shows the B-spline control points, not the trajectory."""
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from traj_utils.msg import Bspline


def deboor(u, p, knots, pts):
    k = int(np.clip(np.searchsorted(knots, u, side="right") - 1, p, len(pts) - 1))
    d = [pts[j + k - p].copy() for j in range(p + 1)]
    for r in range(1, p + 1):
        for j in range(p, r - 1, -1):
            den = knots[j + 1 + k - r] - knots[j + k - p]
            a = 0.0 if den == 0 else (u - knots[j + k - p]) / den
            d[j] = (1.0 - a) * d[j - 1] + a * d[j]
    return d[p]


def cb(msg):
    p, knots = msg.order, np.array(msg.knots)
    pts = np.array([[q.x, q.y, q.z] for q in msg.pos_pts])
    if len(pts) <= p:
        return
    u0, u1 = knots[p], knots[len(knots) - 1 - p]
    path = Path()
    path.header.frame_id = "world"
    path.header.stamp = rospy.Time.now()
    for u in np.linspace(u0, u1, 120):
        x, y, z = deboor(u, p, knots, pts)
        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)
    pub.publish(path)


rospy.init_node("bspline_to_path")
pub = rospy.Publisher("/planning/planned_path", Path, queue_size=1, latch=True)
rospy.Subscriber("/drone_0_planning/bspline", Bspline, cb, queue_size=1)
rospy.spin()
