#!/usr/bin/env python

import rospy
from geometry_msgs.msg import Twist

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
    rospy.init_node('cmd_vel_test_steering')

    rospy.loginfo("Going straight for 3 seconds...")
    publish_cmd_vel(5.0, 0.0, 2.0)

    rospy.loginfo("Turning right while moving forward for 2 seconds...")
    publish_cmd_vel(4.0, 2.0, 2.0)  # adjust angular_z as needed

    rospy.loginfo("Going straight for 3 seconds...")
    publish_cmd_vel(5.0, 0.5, 2.0)
    publish_cmd_vel(4.0, 0.0, 2.0)
    publish_cmd_vel(3.0, 0.0, 2.0)
    publish_cmd_vel(2.0, 0.12, 2.0)
    publish_cmd_vel(3.0, 0.0, 5.0)
    publish_cmd_vel(10.0, 0.0, 9.0)
    publish_cmd_vel(0.0, 0.09, 2.0)
    rospy.loginfo("Stopping...")
    publish_cmd_vel(0.0, 0.0, 1.0)

    rospy.loginfo("Test complete.")
