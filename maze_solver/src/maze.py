#!/usr/bin/python3

import math
import rospy
from time import sleep
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

rospy.init_node("maze_searcher", anonymous = False)
cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size = 10)

default_distance = 0.5
linear_vel = 0.2
angular_vel = 0.2
dt = 0.005

# gains for angular PID controller
Kp = 2
Ki = 0.001
Kd = 30


def finding_wall():
    min_distance = math.inf
    curr_angle = 0

    laser_msg = rospy.wait_for_message("/scan", LaserScan)

    list_1 = list(range(0, 6)) + list(range(180, 360))
    for i in list_1:
        if laser_msg.ranges[i] < min_distance:
            curr_angle = i
            min_distance = laser_msg.ranges[i]

    return curr_angle, min_distance


def turning():
    # turn to left
    goal_angle = 270
    twist = Twist()
    twist.angular.z = angular_vel
    cmd_pub.publish(twist)

    while True:
        wall_angle, wall_distance = finding_wall()

        if (goal_angle - 3) <= wall_angle <= (goal_angle + 3):
            cmd_pub.publish(Twist())
            break


def first_time():
    twist = Twist()
    twist.linear.x = linear_vel

    while True:
        cmd_pub.publish(twist)

        wall_angle, wall_distance = finding_wall()

        if wall_distance <= (default_distance + 0.05):
            print(f"angle:{wall_angle} and distance:{wall_distance}")
            cmd_pub.publish(Twist())
            break

    turning()

    twist = Twist()
    twist.linear.x = 0.5
    cmd_pub.publish(Twist())
    sleep(1)


def following_wall():
    print("following_wall has started")
    twist = Twist()
    total_ang_error = 0
    last_ang_error = 0

    while not rospy.is_shutdown():
        list_2 = list(range(0, 5)) + list(range(355, 360))

        wall_angle, wall_distance = finding_wall()

        if wall_angle in list_2:
            turning()
            twist = Twist()
            twist.linear.x = 0.1
            cmd_pub.publish(Twist())
            sleep(1)
            continue

        dist_error = default_distance - wall_distance
        total_ang_error += (dist_error * dt)

        twist.linear.x = linear_vel

        P = Kp * dist_error
        I = Ki * total_ang_error
        D = Kd * (dist_error - last_ang_error)

        twist.angular.z = P + I + D

        last_ang_error = dist_error
        cmd_pub.publish(twist)
        rospy.sleep(dt)


if __name__ == "__main__":
    first_time()
    following_wall()
