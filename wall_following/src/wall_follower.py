#!/usr/bin/python3

import rospy
import math
from time import sleep
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

Kp = 2
Ki = 0.001
Kd = 30
dt = 0.005
linear_vel = 0.2
angular_vel = 0.2
target_dist = 0.5
target_angle = 270
dist_threshold = 0.05
angle_threshold = 3

def wall_finding():
    curr_angle = 0
    min_dist = math.inf
    laser_data = rospy.wait_for_message("/scan", LaserScan)

    for i in range(360):
        if laser_data.ranges[i] < min_dist:
            min_dist = laser_data.ranges[i]
            curr_angle = i

    return curr_angle, min_dist

def turning():
    # Turn to left
    twist = Twist()
    twist.angular.z = angular_vel
    cmd_publisher.publish(twist)

    while True:
        wall_angle, wall_dist = wall_finding()
        if ((target_angle - angle_threshold) <= wall_angle) and (wall_angle <= (target_angle + angle_threshold)):
            cmd_publisher.publish(Twist())
            break

def first_time():
    twist = Twist()
    twist.linear.x = linear_vel

    while True:
        cmd_publisher.publish(twist)
        wall_angle, wall_dist = wall_finding()
        if wall_dist <= (target_dist + dist_threshold):
            cmd_publisher.publish(Twist())
            break

    turning()
    twist = Twist()
    twist.linear.x = 0.5
    cmd_publisher.publish(Twist())
    sleep(1)

def wall_following():
    total_ang_error = 0
    prev_angu_error = 0
    twist = Twist()

    while not rospy.is_shutdown():
        twist.linear.x = linear_vel
        wall_angle, wall_dist = wall_finding()
        dist_error = target_dist - wall_dist
        total_ang_error += (dist_error * dt)
        P = Kp * dist_error
        I = Ki * total_ang_error
        D = Kd * (dist_error - prev_angu_error)
        twist.angular.z = P + I + D

        prev_angu_error = dist_error
        cmd_publisher.publish(twist)
        rospy.sleep(dt)

if __name__ == "__main__":
    try:
        rospy.init_node("wall_follower", anonymous=False)
        cmd_publisher = rospy.Publisher("/cmd_vel", Twist, queue_size = 10)
        first_time()
        wall_following()

    except rospy.ROSInterruptException:
        pass
