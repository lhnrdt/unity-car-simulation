#!/usr/bin/env python

from simulation.msg import VehicleControl
import rospy
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav_msgs.msg import Path
import matplotlib.pyplot as plt
import math


# Store history
time_history = []
ref_speed_history = []
act_speed_history = []
ref_steering_history = []
act_heading_history = []
throttle_history = []
brake_history = []
steering_history = []


# Global state
ref_speed = 0.0
act_speed = 0.0
ref_heading = 0.0
act_heading = 0.0
throttle = 0.0
brake = 0.0
steering = 0.0
last_pose_msg = None


def car_command_callback(msg):
    global throttle, brake, steering
    throttle = msg.Throttle
    brake = msg.Brake
    steering = msg.Steering


def cmd_vel_callback(msg):
    global ref_speed
    ref_speed = msg.linear.x


def twist_callback(msg):
    global act_speed, last_pose_msg
    # Use last pose to get orientation
    if last_pose_msg is not None:
        orientation = last_pose_msg.pose.orientation
        import tf.transformations as tft
        euler = tft.euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
        yaw = euler[2]
        vx_world = msg.twist.linear.x
        vy_world = msg.twist.linear.y
        # Transform world velocity to local frame
        vx_local = math.cos(-yaw) * vx_world - math.sin(-yaw) * vy_world
        act_speed = vx_local
    else:
        act_speed = msg.twist.linear.x


def pose_callback(msg):
    global act_heading, last_pose_msg
    last_pose_msg = msg
    orientation = msg.pose.orientation
    import tf.transformations as tft
    euler = tft.euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
    act_heading = euler[2]  # yaw


def local_plan_callback(msg):
    global ref_heading
    if not msg.poses:
        return

    # Choose a lookahead point (e.g., 5th one)
    lookahead_idx = min(5, len(msg.poses) - 1)
    target = msg.poses[lookahead_idx].pose.position
    current = msg.poses[0].pose.position

    dx = target.x - current.x
    dy = target.y - current.y
    ref_heading = math.atan2(dy, dx)


def update_plot(event):
    global time_history, ref_speed_history, act_speed_history
    global ref_steering_history, act_heading_history
    global throttle_history, brake_history, steering_history
    global throttle, brake, steering

    now = rospy.get_time()
    time_history.append(now)
    ref_speed_history.append(ref_speed)
    act_speed_history.append(act_speed)
    ref_steering_history.append(ref_heading)
    act_heading_history.append(act_heading)
    throttle_history.append(throttle)
    brake_history.append(brake)
    steering_history.append(steering)

    if len(time_history) > 200:
        time_history = time_history[-200:]
        ref_speed_history = ref_speed_history[-200:]
        act_speed_history = act_speed_history[-200:]
        ref_steering_history = ref_steering_history[-200:]
        act_heading_history = act_heading_history[-200:]
        throttle_history = throttle_history[-200:]
        brake_history = brake_history[-200:]
        steering_history = steering_history[-200:]

    plt.clf()
    plt.subplot(3, 1, 1)
    plt.title("Speed Tracking")
    plt.plot(time_history, ref_speed_history, label="Ref Speed", color="blue")
    plt.plot(time_history, act_speed_history, label="Actual Speed", color="red")
    plt.ylabel("Speed (m/s)")
    plt.legend()
    plt.grid(True)

    plt.subplot(3, 1, 2)
    plt.title("Steering (Heading) Tracking")
    plt.plot(time_history, ref_steering_history, label="Ref Heading", color="blue")
    plt.plot(time_history, act_heading_history, label="Actual Heading", color="red")
    plt.ylabel("Yaw (rad)")
    plt.xlabel("")
    plt.legend()
    plt.grid(True)

    plt.subplot(3, 1, 3)
    plt.title("Control Inputs")
    plt.plot(time_history, throttle_history, label="Throttle", color="green")
    plt.plot(time_history, brake_history, label="Brake", color="orange")
    plt.plot(time_history, steering_history, label="Steering", color="purple")
    plt.ylabel("Input Value")
    plt.xlabel("Time (s)")
    plt.legend()
    plt.grid(True)

    plt.tight_layout()
    plt.pause(0.001)


if __name__ == '__main__':
    rospy.init_node("tracking_plotter")

    rospy.Subscriber("/cmd_vel", Twist, cmd_vel_callback)
    rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/CoM/twist", TwistStamped, twist_callback)
    rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped, pose_callback)
    rospy.Subscriber("/move_base/TebLocalPlannerROS/local_plan", Path, local_plan_callback)
    rospy.Subscriber("/car_command", VehicleControl, car_command_callback)

    plt.ion()
    rospy.Timer(rospy.Duration(0.1), update_plot)  # 10 Hz update

    rospy.spin()
