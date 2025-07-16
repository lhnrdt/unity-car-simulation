#!/usr/bin/env python3

import rospy
import psutil
import time
from std_msgs.msg import Header
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
import threading

class PerformanceMonitor:
    def __init__(self):
        rospy.init_node('performance_monitor', anonymous=True)
        
        # Performance tracking
        self.cpu_usage = []
        self.memory_usage = []
        self.topic_frequencies = {}
        self.last_message_times = {}
        
        # Subscribe to key topics
        rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, 
                        lambda msg: self.topic_callback('global_costmap', msg.header.stamp))
        rospy.Subscriber('/move_base/local_costmap/costmap', OccupancyGrid, 
                        lambda msg: self.topic_callback('local_costmap', msg.header.stamp))
        rospy.Subscriber('/slice_scan', LaserScan, 
                        lambda msg: self.topic_callback('slice_scan', msg.header.stamp))
        rospy.Subscriber('/move_base/NavfnROS/plan', Path, 
                        lambda msg: self.topic_callback('global_plan', msg.header.stamp))
        
        # Start monitoring thread
        self.monitor_thread = threading.Thread(target=self.system_monitor)
        self.monitor_thread.daemon = True
        self.monitor_thread.start()
        
        # Timer for periodic reporting
        self.report_timer = rospy.Timer(rospy.Duration(10.0), self.report_performance)
        
        rospy.loginfo("Performance monitor started")
    
    def topic_callback(self, topic_name, timestamp):
        """Track topic message frequency"""
        current_time = time.time()
        if topic_name in self.last_message_times:
            time_diff = current_time - self.last_message_times[topic_name]
            if topic_name not in self.topic_frequencies:
                self.topic_frequencies[topic_name] = []
            self.topic_frequencies[topic_name].append(1.0 / time_diff if time_diff > 0 else 0)
            # Keep only last 10 measurements
            if len(self.topic_frequencies[topic_name]) > 10:
                self.topic_frequencies[topic_name].pop(0)
        
        self.last_message_times[topic_name] = current_time
    
    def system_monitor(self):
        """Monitor system resources"""
        while not rospy.is_shutdown():
            try:
                # CPU usage
                cpu_percent = psutil.cpu_percent(interval=1.0)
                self.cpu_usage.append(cpu_percent)
                if len(self.cpu_usage) > 10:
                    self.cpu_usage.pop(0)
                
                # Memory usage
                memory = psutil.virtual_memory()
                self.memory_usage.append(memory.percent)
                if len(self.memory_usage) > 10:
                    self.memory_usage.pop(0)
                
                time.sleep(2.0)
            except Exception as e:
                rospy.logwarn(f"Error in system monitoring: {e}")
    
    def report_performance(self, event):
        """Report performance metrics"""
        if not self.cpu_usage or not self.memory_usage:
            return
        
        avg_cpu = sum(self.cpu_usage) / len(self.cpu_usage)
        avg_memory = sum(self.memory_usage) / len(self.memory_usage)
        
        rospy.loginfo("=== Performance Report ===")
        rospy.loginfo(f"CPU Usage: {avg_cpu:.1f}% (avg)")
        rospy.loginfo(f"Memory Usage: {avg_memory:.1f}% (avg)")
        
        for topic, frequencies in self.topic_frequencies.items():
            if frequencies:
                avg_freq = sum(frequencies) / len(frequencies)
                rospy.loginfo(f"{topic}: {avg_freq:.2f} Hz (avg)")
        
        rospy.loginfo("=========================")

if __name__ == '__main__':
    try:
        monitor = PerformanceMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass 