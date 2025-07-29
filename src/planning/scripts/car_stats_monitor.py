
#!/usr/bin/env python3

""" Quick script to monitor car statistics such as velocity, acceleration, and turning radius.
This was used to determine the car's capabilities and limitations for the trajectory planner.
 """

import rospy
import tf
import numpy as np
from collections import deque


class CarStatsMonitor:
    def __init__(self):
        rospy.init_node('car_stats_monitor')
        self.listener = tf.TransformListener()
        self.frame = rospy.get_param('~frame', 'OurCar/INS')
        self.base_frame = rospy.get_param('~base_frame', 'world')
        self.history = deque(maxlen=10000)
        self.stats = {
            'max_vel_x': 0.0,
            'max_vel_x_backwards': 0.0,
            'acc_lim_x': 0.0,
            'max_vel_theta': 0.0,
            'acc_lim_theta': 0.0,
            'min_turning_radius': float('inf')
        }

    def run(self):
        rate = rospy.Rate(50)
        last_time = None
        last_pos = None
        last_yaw = None
        last_vel_x = None
        last_vel_theta = None
        last_print = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            try:
                (trans, rot) = self.listener.lookupTransform(self.base_frame, self.frame, rospy.Time(0))
                t = rospy.Time.now().to_sec()
                x, y = trans[0], trans[1]
                yaw = tf.transformations.euler_from_quaternion(rot)[2]
                if last_time is not None:
                    dt = t - last_time
                    if dt > 0.001:
                        dx = x - last_pos[0]
                        dy = y - last_pos[1]
                        d_yaw = self.angle_diff(yaw, last_yaw)
                        vel_x = (dx * np.cos(last_yaw) + dy * np.sin(last_yaw)) / dt
                        vel_theta = d_yaw / dt
                        acc_x = 0.0
                        acc_theta = 0.0
                        if last_vel_x is not None:
                            acc_x = (vel_x - last_vel_x) / dt
                        if last_vel_theta is not None:
                            acc_theta = (vel_theta - last_vel_theta) / dt
                        # Update stats
                        self.stats['max_vel_x'] = max(self.stats['max_vel_x'], vel_x)
                        self.stats['max_vel_x_backwards'] = min(self.stats['max_vel_x_backwards'], vel_x)
                        self.stats['acc_lim_x'] = max(self.stats['acc_lim_x'], abs(acc_x))
                        self.stats['max_vel_theta'] = max(self.stats['max_vel_theta'], abs(vel_theta))
                        self.stats['acc_lim_theta'] = max(self.stats['acc_lim_theta'], abs(acc_theta))
                        # Turning radius
                        if abs(vel_theta) > 1e-3:
                            turning_radius = abs(vel_x / vel_theta)
                            if turning_radius > 0.1:  # Ignore tiny radii due to noise
                                self.stats['min_turning_radius'] = min(self.stats['min_turning_radius'], turning_radius)
                        last_vel_x = vel_x
                        last_vel_theta = vel_theta
                last_time = t
                last_pos = (x, y)
                last_yaw = yaw
                # Print stats every 0.1 seconds
                if t - last_print >= .1:
                    self.print_stats()
                    last_print = t
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                pass
            rate.sleep()

    @staticmethod
    def angle_diff(a, b):
        d = a - b
        while d > np.pi:
            d -= 2 * np.pi
        while d < -np.pi:
            d += 2 * np.pi
        return d

    def print_stats(self):
        print("\nCar Statistics:")
        print("max_vel_x: {:.3f} m/s".format(self.stats['max_vel_x']))
        print("max_vel_x_backwards: {:.3f} m/s".format(self.stats['max_vel_x_backwards']))
        print("acc_lim_x: {:.3f} m/s²".format(self.stats['acc_lim_x']))
        print("max_vel_theta: {:.3f} rad/s".format(self.stats['max_vel_theta']))
        print("acc_lim_theta: {:.3f} rad/s²".format(self.stats['acc_lim_theta']))
        print("min_turning_radius: {:.3f} m".format(self.stats['min_turning_radius']))


if __name__ == '__main__':
    monitor = CarStatsMonitor()
    try:
        monitor.run()
    except KeyboardInterrupt:
        monitor.print_stats()
