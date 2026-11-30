#!/usr/bin/env python3
"""Undo the Mid-360 mounting tilt on FAST_LIO's output, so everything downstream sees a level world and a level body.

FAST_LIO's world frame (camera_init) is the Mid-360 IMU frame at start-up, so with a nose-down mounted lidar its
"world" is tilted by the same angle, and its /Odometry attitude is the lidar's, not the drone's.
  /lio/Odometry         -> /Odometry          frame world (level, origin = Mid-360 at start-up), child base_link:
                                              position = Mid-360 centre (as before), attitude = level base_link,
                                              twist.linear = world-frame velocity
  /lio/cloud_registered -> /cloud_registered  frame world
Consumers (px4ctrl, ego-planner, odom_to_vision_pose -> PX4 EKF2, RViz) keep using /Odometry and /cloud_registered.

Mount: Mid-360 pitched nose-down by ~lidar_pitch_deg about base_link y (0 = level: output == input, only relabelled).
Assumes the drone sits level while FAST_LIO initialises; at start-up the Livox IMU gravity direction is checked
against lidar_pitch_deg and a warning is printed if they disagree (SDF / real mount and parameter out of sync)."""
import math
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu


def qmul(a, b):  # quaternions as (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def main():
    rospy.init_node("lio_level")
    pitch = math.radians(rospy.get_param("~lidar_pitch_deg", 25.0))
    c, s = math.cos(pitch), math.sin(pitch)
    R = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)   # world <- camera_init (= Ry(pitch))
    qR = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    qRi = (0.0, -qR[1], 0.0, qR[3])
    pub_odom = rospy.Publisher("/Odometry", Odometry, queue_size=10)
    pub_cloud = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=5)

    def odom_cb(m):
        o = Odometry()
        o.header = m.header
        o.header.frame_id = "world"
        o.child_frame_id = "base_link"
        p, v, q = m.pose.pose.position, m.twist.twist.linear, m.pose.pose.orientation
        px, py, pz = R.dot((p.x, p.y, p.z))
        vx, vy, vz = R.dot((v.x, v.y, v.z))
        # R_world_base = R * R_camerainit_lidar * R^T   (lidar sits on base_link rotated by R)
        qb = qmul(qmul(qR, (q.x, q.y, q.z, q.w)), qRi)
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = px, py, pz
        oq = o.pose.pose.orientation
        oq.x, oq.y, oq.z, oq.w = qb
        o.pose.covariance = m.pose.covariance
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = vx, vy, vz
        o.twist.twist.angular = m.twist.twist.angular
        o.twist.covariance = m.twist.covariance
        pub_odom.publish(o)

    def cloud_cb(m):
        off = {f.name: f.offset for f in m.fields}
        data = bytearray(m.data)
        if len(data) and pitch != 0.0:
            a = np.frombuffer(data, dtype=np.float32)          # FAST_LIO: PointXYZINormal, float32, 4-byte aligned
            st = m.point_step // 4
            xyz = np.vstack([a[off[k] // 4::st] for k in ("x", "y", "z")]).astype(np.float64)
            nx, ny, nz = R.dot(xyz)
            a[off["x"] // 4::st], a[off["y"] // 4::st], a[off["z"] // 4::st] = nx, ny, nz
        out = PointCloud2(header=m.header, height=m.height, width=m.width, fields=m.fields, is_bigendian=m.is_bigendian,
                          point_step=m.point_step, row_step=m.row_step, data=bytes(data), is_dense=m.is_dense)
        out.header.frame_id = "world"
        pub_cloud.publish(out)

    acc = []

    def imu_cb(m):  # one-shot mount check from gravity (drone on the ground)
        if len(acc) >= 100:
            return
        acc.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        if len(acc) == 100:
            ax, ay, az = np.mean(acc, axis=0)
            est_p, est_r = math.degrees(math.atan2(-ax, az)), math.degrees(math.atan2(ay, az))
            msg = "Mid-360 mount from gravity: pitch %.1f deg (nose-down +), roll %.1f deg; lidar_pitch_deg = %.1f" % (
                est_p, est_r, math.degrees(pitch))
            if abs(est_p - math.degrees(pitch)) > 3.0 or abs(est_r) > 3.0:
                rospy.logwarn(msg + "  -> MISMATCH: drone not level at start-up, or SDF/mount and lidar_pitch_deg differ")
            else:
                rospy.loginfo(msg)
            imu_sub.unregister()

    rospy.Subscriber("/lio/Odometry", Odometry, odom_cb, queue_size=10, tcp_nodelay=True)
    rospy.Subscriber("/lio/cloud_registered", PointCloud2, cloud_cb, queue_size=2, buff_size=2 ** 24)
    imu_sub = rospy.Subscriber(rospy.get_param("~imu_topic", "/livox/imu"), Imu, imu_cb, queue_size=200)
    rospy.loginfo("lio_level: lidar pitch %.1f deg, /lio/Odometry,/lio/cloud_registered -> /Odometry,/cloud_registered",
                  math.degrees(pitch))
    rospy.spin()


if __name__ == "__main__":
    main()
