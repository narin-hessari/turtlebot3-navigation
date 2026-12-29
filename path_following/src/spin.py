#!/usr/bin/python3

import tf
import math
import rospy
import numpy as np
from time import sleep
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

def updating_odom():
    return rospy.wait_for_message("/odom", Odometry)

def get_heading(odom_data):
    orientation = odom_data.pose.pose.orientation
    roll, pitch, yaw = tf.transformations.euler_from_quaternion((
        orientation.x, orientation.y, orientation.z, orientation.w
    ))
    return yaw

def get_position(odom_data):
    position = odom_data.pose.pose.position
    x, y = round(position.x, 1), round(position.y, 1)
    return x, y

def euclidean_distance(x1, x2, y1, y2):
    dx = x2 - x1
    dy = y2 - y1
    distance = math.sqrt(dx ** 2 + dy ** 2)
    return distance

def make_path():
    # making spin path
    a = 0.17
    k = math.tan(a)
    X, Y = [], []

    for i in range(150):
        t = i * math.pi / 20
        dx = a * math.cos(t) * math.exp(k * t)
        dy = a * math.sin(t) * math.exp(k * t)
        X.append(dx)
        Y.append(dy)

    return X, Y

def find_goal(X, Y, pose_x, pose_y, orientation, epsilon, mode=0):
    curr_min = float('inf')
    curr_x = 0
    curr_y = 0

    if mode == 0:
        for i in range(len(X)):
            curr_dist = euclidean_distance(pose_x, X[i], pose_y, Y[i])
            if curr_dist < curr_min:
                curr_min = curr_dist
                curr_x = X[i]
                curr_y = Y[i]

    elif mode == 1:
        for i in range(len(X)):
            diff_ang = np.arctan2((Y[i] - pose_y), (X[i] - pose_x))
            if orientation > 0:
                if (orientation - math.pi) < diff_ang < orientation:
                    sign = -1

                else:
                    sign = +1

            else:
                if orientation < diff_ang < (orientation + math.pi):
                    sign = +1

                else:
                    sign = -1

            diff_ang = sign * (math.pi - abs(abs(orientation - diff_ang) - math.pi))
            if -math.pi/2 < diff_ang < math.pi/2:
                curr_dist = euclidean_distance(pose_x, X[i], pose_y, Y[i])

                if abs(epsilon) < curr_dist < curr_min:
                    curr_min = curr_dist
                    curr_x = X[i]
                    curr_y = Y[i]

    return curr_x, curr_y, curr_min

def get_ang_error(orientation, orientation_goal):
    if orientation > 0:
        if (orientation - math.pi) < orientation_goal < orientation:
            sign = -1

        else:
            sign = +1

    else:
        if orientation < orientation_goal < (orientation + math.pi):
            sign = +1

        else:
            sign = -1

    result = sign * (math.pi - abs(abs(orientation - orientation_goal) - math.pi))
    return result

def get_lin_error(X, Y, pose_x, pose_y, orientation, epsilon):
    mode = 0
    _, _, lin_error = find_goal(X, Y, pose_x, pose_y, orientation, epsilon)
    if lin_error < epsilon:
        mode = 1

    x_goal, y_goal, lin_error = find_goal(X, Y, pose_x, pose_y, orientation, epsilon, mode=mode)
    orientation_goal = float("{:.2f}".format(np.arctan2((y_goal - pose_y), (x_goal - pose_x))))
    return x_goal, y_goal, orientation_goal, lin_error

def PID_controller(cmd_pub):
    # #Angular speed PID gains
    Kp_ang = 2.0
    Ki_ang = 0.001
    Kd_ang = 0.5

    # Linear speed PID gains
    Kp_lin = 0.5
    Ki_lin = 0.05
    Kd_lin = 2.0

    dt = 0.05
    epsilon = 0.2
    error = []

    x_goal, y_goal = 0, 0
    orientation_goal = 0
    odom_data = updating_odom()
    pose_x, pose_y = get_position(odom_data)
    orientation = get_heading(odom_data)

    state = 0
    X, Y = make_path()

    twist = Twist()
    last_ang_error = 0
    last_lin_error = 0
    total_ang_error = 0
    total_lin_error = 0

    while not rospy.is_shutdown():
        odom_data = updating_odom()
        orientation = get_heading(odom_data)
        pose_x, pose_y = get_position(odom_data)
        x_goal, y_goal, orientation_goal, lin_error = get_lin_error(X, Y, pose_x, pose_y, orientation, epsilon)
        ang_error = get_ang_error(orientation, orientation_goal)

        error.append(lin_error)
        total_lin_error += lin_error * dt
        total_ang_error += ang_error * dt

        # PID for linear speed
        P = Kp_lin * lin_error
        I = Ki_lin * total_lin_error
        D = Kd_lin * (lin_error - last_lin_error)
        twist.linear.x = P + I + D
        last_lin_error = lin_error

        # PID for angular speed
        P = Kp_ang * ang_error
        I = Ki_ang * total_ang_error
        D = Kd_ang * (ang_error - last_ang_error)
        twist.angular.z = P + I + D
        last_ang_error = ang_error

        cmd_pub.publish(twist)
        rospy.sleep(dt)

    rospy.sleep(20)

if __name__ == "__main__":
    try:
        rospy.init_node("spin", anonymous = False)
        cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size = 10)
        rospy.sleep(5)
        PID_controller(cmd_pub)

    except rospy.ROSInterruptException:
        pass
