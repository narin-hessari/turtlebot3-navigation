#!/usr/bin/env python3

import rospy
import math
import std_msgs.msg
from obstacle_detection.msg import closest_obstacle
from sensor_msgs.msg import LaserScan

global pub_obstacle

def callback(data):
    closest_idx = -1
    ranges = data.ranges
    min_distance = data.range_max
    pub_obstacle = rospy.Publisher('ClosestObstacle', closest_obstacle, queue_size = 10)

    for idx in range(len(ranges)):
        r = data.ranges[idx]

        if r < min_distance and r <= data.range_max and r >= data.range_min and not math.isnan(r):
            closest_idx = idx
            min_distance = r

    if closest_idx != -1:
        nearest_obstacle = closest_obstacle()
        nearest_obstacle.direction = data.angle_increment * closest_idx
        nearest_obstacle.distance = min_distance
        pub_obstacle.publish(nearest_obstacle)


def sensor_func():
    rospy.init_node('sensor_node', anonymous = True)
    rospy.Subscriber('scan', LaserScan, callback)
    rospy.spin()


if __name__ == "__main__":
    try:
        sensor_func()
    except rospy.ROSInterruptException:
        pass
