#!/usr/bin/env python3
"""Forward FAST_LIO /Odometry (camera_init frame, ENU-aligned at startup) to /mavros/vision_pose/pose."""
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


def main():
    rospy.init_node("odom_to_vision_pose")
    in_topic = rospy.get_param("~odom_topic", "/Odometry")
    out_topic = rospy.get_param("~vision_topic", "/mavros/vision_pose/pose")
    pub = rospy.Publisher(out_topic, PoseStamped, queue_size=10)

    def cb(odom):
        msg = PoseStamped()
        msg.header.stamp = odom.header.stamp  # keep LIO timestamp; PX4 timesyncs it
        msg.header.frame_id = "map"
        msg.pose = odom.pose.pose
        pub.publish(msg)

    rospy.Subscriber(in_topic, Odometry, cb, queue_size=10, tcp_nodelay=True)
    rospy.loginfo("forwarding %s -> %s", in_topic, out_topic)
    rospy.spin()


if __name__ == "__main__":
    main()
