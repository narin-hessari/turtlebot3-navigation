#!/usr/bin/python3

import tf
import math
import rospy
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

rospy.init_node("rectangle", anonymous=False)
cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
odom_data = rospy.wait_for_message("/odom", Odometry)

# gains for linear PID
Kp_lin = 0.5
Ki_lin = 0.001
Kd_lin = 1.0

# gains for angular PID
Kp_ang = 2.0
Ki_ang = 0.001
Kd_ang = 1.0

dt = 0.05
epsilon = 0.2
x_pose = 1
x_goal = 0
y_pose = 1
y_goal = 0
orientation = 0
orientation_goal = 0
error = []

# making rectangle path
X1 = np.linspace(-3, 3 , 100)
Y1 = np.array([2]*100)


Y2 = np.linspace(2, -2 , 100)
X2 = np.array([3]*100)

X3 = np.linspace(3, -3 , 100)
Y3 = np.array([-2]*100)

Y4 = np.linspace(-2, 2 , 100)
X4 = np.array([-3]*100)

X = np.concatenate([X1, X2, X3, X4])
Y = np.concatenate([Y1, Y2, Y3, Y4])

def updating_odom():
    global odom_data
    odom_data = rospy.wait_for_message("/odom", Odometry)

def get_heading():
    msg = odom_data.pose.pose.orientation
    roll, pitch, yaw = tf.transformations.euler_from_quaternion((
        msg.x, msg.y, msg.z, msg.w
    ))
    return yaw

def get_pose():
    msg = odom_data.pose.pose.position
    x, y = float("{:.1f}".format(msg.x)), float("{:.1f}".format(msg.y))
    return x, y

def euclidean_distance(x1, x2, y1, y2):
    dx = x2 - x1
    dy = y2 - y1
    distance = math.sqrt(dx ** 2 + dy ** 2)
    return distance

def find_goal(mode = 0):
    global x_goal, y_goal
    curr_min = math.inf
    curr_x = 0
    curr_y = 0

    if mode == 0:
        for i in range(len(X)):
            curr_dist = euclidean_distance(x_pose, X[i], y_pose, Y[i])
            if curr_dist < curr_min:
                curr_min = curr_dist
                curr_x = X[i]
                curr_y = Y[i]

    elif mode == 1:
        for i in range(len(X)):
            diff_ang = float("{:.2f}".format(np.arctan2((Y[i] - y_pose), (X[i] - x_pose))))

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
            if -math.pi / 2 < diff_ang < math.pi / 2:
                curr_dist = euclidean_distance(x_pose, X[i], y_pose, Y[i])

                if abs(epsilon) < curr_dist < curr_min:
                    curr_min = curr_dist
                    curr_x = X[i]
                    curr_y = Y[i]

    x_goal = curr_x
    y_goal = curr_y
    return curr_min

def get_error_ang():
    global orientation, orientation_goal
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

def get_error_lin():
    mode = 0
    if find_goal() < epsilon:
        mode = 1

    find_goal(mode = mode)
    global orientation_goal
    orientation_goal = float("{:.2f}".format(np.arctan2((y_goal - y_pose), (x_goal - x_pose))))
    error_lin = find_goal(mode = mode)
    return error_lin

def PID_controller():
    twist = Twist()
    last_error_ang = 0
    last_error_lin = 0
    total_error_ang = 0
    total_error_lin = 0

    while not rospy.is_shutdown():
        updating_odom()
        global orientation, x_pose, y_pose
        orientation = get_heading()
        x_pose, y_pose = get_pose()

        error_lin = get_error_lin()
        error_ang = get_error_ang()

        error.append(error_lin)
        total_error_lin += (dt * error_lin)
        total_error_ang += (dt * error_ang)

        # PID for linear speed
        P = Kp_lin * error_lin
        I = Ki_lin * total_error_lin
        D = Kd_lin * (error_lin - last_error_lin)
        twist.linear.x = P + I + D
        last_error_lin = error_lin

        # PID for angular speed
        P = Kp_ang * error_ang
        I = Ki_ang * total_error_ang
        D = Kd_ang * (error_ang - last_error_ang)
        twist.angular.z = P + I + D
        last_error_ang = error_ang

        cmd_pub.publish(twist)
        rospy.sleep(dt)

def on_shutdown():
    cmd_pub.publish(Twist())
    rospy.sleep(20)

if __name__ == "__main__":
    try:
        PID_controller()

    except rospy.ROSInterruptException:
        pass
