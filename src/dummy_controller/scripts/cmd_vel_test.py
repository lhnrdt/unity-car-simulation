#!/usr/bin/env python

import rospy
from geometry_msgs.msg import Twist
import time

def publish_cmd_vel(linear_x, angular_z, duration):
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    msg = Twist()
    msg.linear.x = linear_x
    msg.angular.z = angular_z

    rate = rospy.Rate(10)  # 10 Hz
    start_time = rospy.Time.now().to_sec()
    end_time = start_time + duration

    while rospy.Time.now().to_sec() < end_time:
        pub.publish(msg)
        rate.sleep()

    # Stop after movement
    msg.linear.x = 0.0
    msg.angular.z = 0.0
    pub.publish(msg)

if __name__ == "__main__":
    rospy.init_node('cmd_vel_test_sequence')

    rospy.loginfo("Going forward 5seconds...")
    publish_cmd_vel(5.0, 0.0, 5.0)

    rospy.sleep(5.0)

    rospy.loginfo("Going backward 5seconds...")
    publish_cmd_vel(-5.0, 0.0, 5.0)

    rospy.loginfo("Test complete. Vehicle stopped.")

