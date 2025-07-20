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
    global ref_speed, ref_heading
    ref_speed = msg.linear.x
    ref_heading = msg.angular.z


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
    # Speed Tracking
    ax1 = plt.subplot2grid((4, 3), (0, 0), colspan=3)
    ax1.set_title("Speed Tracking")
    ax1.plot(time_history, ref_speed_history, label="Ref Speed", color="blue")
    ax1.plot(time_history, act_speed_history, label="Actual Speed", color="red")
    ax1.set_ylabel("Speed (m/s)")
    ax1.legend()
    ax1.grid(True)

    # Heading Tracking
    ax2 = plt.subplot2grid((4, 3), (1, 0), colspan=2)
    ax2.set_title("Steering (Heading) Tracking")
    ax2.plot(time_history, ref_steering_history, label="Ref Heading", color="blue")
    ax2.plot(time_history, act_heading_history, label="Actual Heading", color="red")
    ax2.set_ylabel("Yaw (rad)")
    ax2.legend()
    ax2.grid(True)

    # Arrow indicators for heading (right of heading plot)
    ax_arrow = plt.subplot2grid((4, 3), (1, 2), rowspan=2)
    ax_arrow.set_title("Heading Arrows")
    ax_arrow.set_xlim(-1, 1)
    ax_arrow.set_ylim(-1, 1)
    ax_arrow.set_xticks([])
    ax_arrow.set_yticks([])
    # Draw desired heading (blue) and actual heading (red)
    arrow_len = 0.8
    # Desired
    dx_ref = arrow_len * math.cos(ref_heading)
    dy_ref = arrow_len * math.sin(ref_heading)
    ax_arrow.arrow(0, 0, dx_ref, dy_ref, head_width=0.15, head_length=0.2, fc='blue', ec='blue', label='Ref')
    # Actual
    dx_act = arrow_len * math.cos(act_heading)
    dy_act = arrow_len * math.sin(act_heading)
    ax_arrow.arrow(0, 0, dx_act, dy_act, head_width=0.15, head_length=0.2, fc='red', ec='red', label='Actual')
    ax_arrow.legend(["Ref", "Actual"], loc="upper right")
    ax_arrow.set_aspect('equal')

    # Control Inputs
    ax3 = plt.subplot2grid((4, 3), (2, 0), colspan=2)
    ax3.set_title("Control Inputs")
    ax3.plot(time_history, throttle_history, label="Throttle", color="green")
    ax3.plot(time_history, brake_history, label="Brake", color="orange")
    ax3.set_ylabel("Input Value")
    ax3.legend()
    ax3.grid(True)

    # Steering Input (separate plot)
    ax4 = plt.subplot2grid((4, 3), (3, 0), colspan=3)
    ax4.set_title("Steering Input")
    ax4.plot(time_history, steering_history, label="Steering", color="purple")
    ax4.set_ylabel("Steering")
    ax4.set_xlabel("Time (s)")
    ax4.legend()
    ax4.grid(True)

    plt.tight_layout()
    plt.pause(0.001)


if __name__ == '__main__':
    rospy.init_node("tracking_plotter")

    rospy.Subscriber("/cmd_vel", Twist, cmd_vel_callback)
    rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/CoM/twist", TwistStamped, twist_callback)
    rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped, pose_callback)
    rospy.Subscriber("/car_command", VehicleControl, car_command_callback)

    plt.ion()
    rospy.Timer(rospy.Duration(0.1), update_plot)  # 10 Hz update

    rospy.spin()
