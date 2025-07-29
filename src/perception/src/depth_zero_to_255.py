#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np


class DepthZeroTo255:
    def __init__(self):
        self.bridge = CvBridge()
        self.sub = rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", Image, self.callback, queue_size=1)
        self.pub = rospy.Publisher("/perception/car_detection/image_raw", Image, queue_size=1)

    def callback(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        img_out = np.copy(img)
        # For 16UC1, 255 is a very small distance, so use 65535 (max for uint16) or a large value
        if msg.encoding == "16UC1":
            img_out[img == 0] = 65535
        else:
            img_out[img == 0] = 65535
        out_msg = self.bridge.cv2_to_imgmsg(img_out, encoding="16UC1")
        out_msg.header = msg.header
        self.pub.publish(out_msg)


if __name__ == "__main__":
    rospy.init_node("depth_zero_to_255")
    DepthZeroTo255()
    rospy.spin()
