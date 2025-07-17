#!/usr/bin/env python3

import rospy
from simulation.msg import VehicleControl
from collections import deque
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import time

# --- Data Buffers ---
max_len = 200
time_data = deque(maxlen=max_len)
throttle_data = deque(maxlen=max_len)
steering_data = deque(maxlen=max_len)

# --- Callback ---
def control_callback(msg):
    now = time.time() - start_time
    time_data.append(now)
    throttle_data.append(msg.Throttle)
    steering_data.append(msg.Steering)

# --- Plot Setup ---
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)

# Throttle Plot
line_throttle, = ax1.plot([], [], label="Throttle", color="tab:blue")
ax1.set_ylabel("Throttle")
ax1.set_ylim(-1.1, 1.1)
ax1.grid(True)
ax1.legend(loc="upper right")

# Steering Plot
line_steering, = ax2.plot([], [], label="Steering", color="tab:orange")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Steering")
ax2.set_ylim(-1.1, 1.1)
ax2.grid(True)
ax2.legend(loc="upper right")

def init():
    ax1.set_xlim(0, 10)
    line_throttle.set_data([], [])
    line_steering.set_data([], [])
    return line_throttle, line_steering

def update(frame):
    if not time_data:
        return line_throttle, line_steering

    # Shift X-axis with time
    current_time = time_data[-1]
    ax1.set_xlim(max(0, current_time - 10), current_time + 0.1)

    # Update data
    line_throttle.set_data(time_data, throttle_data)
    line_steering.set_data(time_data, steering_data)
    return line_throttle, line_steering

# --- Main ROS Node ---
def main():
    global start_time
    rospy.init_node("throttle_steering_plotter", anonymous=True)
    rospy.Subscriber("/car_command", VehicleControl, control_callback)
    start_time = time.time()

    ani = animation.FuncAnimation(fig, update, init_func=init, blit=True, interval=50)
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()
