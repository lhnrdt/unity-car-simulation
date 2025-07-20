#!/usr/bin/env python


import rospy
import random
from geometry_msgs.msg import Twist


def publish_cmd_vel(pub, linear_x, angular_z, duration):
    msg = Twist()
    msg.linear.x = linear_x
    msg.angular.z = angular_z

    rate = rospy.Rate(10)  # 10 Hz
    start_time = rospy.Time.now().to_sec()
    end_time = start_time + duration

    while rospy.Time.now().to_sec() < end_time and not rospy.is_shutdown():
        pub.publish(msg)
        rate.sleep()

    # Stop after movement
    msg.linear.x = 0.0
    msg.angular.z = 0.0
    pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node('cmd_vel_accel_test')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    rospy.sleep(1.0)  # Allow publisher to register

    max_speed = 4.0  # m/s (randomized target)
    min_speed = -4.0
    min_accel = 0.5  # m/s^2
    max_accel = 2.0  # m/s^2
    hold_time = 4.0  # seconds to hold at target speed
    rate = rospy.Rate(20)  # 20 Hz
    dt = 1.0 / 20.0

    rospy.loginfo("Cycling between random speeds in [-4, 4] m/s, ramping with random accel [%.1f, %.1f] m/s^2, holding at max for %.1fs", min_accel, max_accel, hold_time)

    current_speed = 0.0
    speed_sequence = [2.0, 0.0, 2.0, -2.0]
    seq_idx = 0
    target_speed = speed_sequence[seq_idx]
    ramp_accel = random.uniform(min_accel, max_accel)
    state = 'ramp'  # ramp, hold
    hold_start = None

    while not rospy.is_shutdown():
        msg = Twist()
        if state == 'ramp':
            # Accelerate/decelerate towards target_speed
            if abs(current_speed - target_speed) > 1e-2:
                direction = 1.0 if target_speed > current_speed else -1.0
                current_speed += direction * ramp_accel * dt
                # Clamp to not overshoot
                if (direction > 0 and current_speed > target_speed) or (direction < 0 and current_speed < target_speed):
                    current_speed = target_speed
            if abs(current_speed - target_speed) < 1e-2:
                state = 'hold'
                hold_start = rospy.Time.now().to_sec()
        elif state == 'hold':
            # Hold at target_speed
            current_speed = target_speed
            if rospy.Time.now().to_sec() - hold_start >= hold_time:
                # Move to next speed in sequence
                seq_idx = (seq_idx + 1) % len(speed_sequence)
                target_speed = speed_sequence[seq_idx]
                ramp_accel = random.uniform(min_accel, max_accel)
                state = 'ramp'

        msg.linear.x = current_speed
        msg.angular.z = 0.0
        pub.publish(msg)
        rate.sleep()
