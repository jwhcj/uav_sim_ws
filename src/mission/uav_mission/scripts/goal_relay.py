#!/usr/bin/env python3
"""/goal_field (any frame, e.g. RViz 2D Nav Goal in 'field') -> /move_base_simple/goal in 'world' (ego-planner frame)."""
import rospy
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transform)
from geometry_msgs.msg import PoseStamped

rospy.init_node("goal_relay")
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf)
pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)


def cb(msg):
    if not msg.header.frame_id:
        msg.header.frame_id = "field"
    msg.header.stamp = rospy.Time(0)  # static TF: use latest
    try:
        out = buf.transform(msg, "world", rospy.Duration(1.0))
    except Exception as e:  # noqa: BLE001
        rospy.logerr("goal_relay: cannot transform %s -> world: %s", msg.header.frame_id, e)
        return
    out.pose.position.z = 0.0  # ego-planner ignores goal z (flies at 1.0) and rejects z < -0.1
    pub.publish(out)
    rospy.loginfo("goal %s(%.2f, %.2f) -> world(%.2f, %.2f)", msg.header.frame_id, msg.pose.position.x,
                  msg.pose.position.y, out.pose.position.x, out.pose.position.y)


rospy.Subscriber("/goal_field", PoseStamped, cb, queue_size=1)
rospy.spin()
