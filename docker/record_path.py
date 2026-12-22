#!/usr/bin/env python3
"""Writes the filter's estimated path (/SeDAR/path, which holds the whole history) to a text file."""
import os
import sys

import rospy
from nav_msgs.msg import Path


def main():
    out = sys.argv[1]
    rospy.init_node("record_path", anonymous=True)

    def callback(msg):
        with open(out + ".tmp", "w") as f:
            for ps in msg.poses:
                p, q = ps.pose.position, ps.pose.orientation
                f.write("%.7f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n"
                        % (ps.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        os.replace(out + ".tmp", out)

    rospy.Subscriber("/SeDAR/path", Path, callback, queue_size=1, buff_size=2 ** 24)
    rospy.spin()


if __name__ == "__main__":
    main()
