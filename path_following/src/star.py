#!/usr/bin/env python3

import tf
import math
import rospy
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class PID_controller:

    def __init__(self):
        rospy.init_node('star')
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        rospy.Subscriber('/odom', Odometry, self.callback)
        rospy.on_shutdown(self.on_shutdown)

        self.x_goal = 0
        self.y_goal = 0
        self.ang_goal = 0

        # gains for linear PID controller
        self.Kp_lin = 0.5
        self.Ki_lin = 0.001
        self.Kd_lin = 1

        # gains for angular PID controller
        self.Kp_ang = 2.0
        self.Ki_ang = 0.001
        self.Kd_ang = 1

        self.epsilon = 0.2
        self.I_lin = 0.0
        self.I_ang = 0.0
        self.last_x_error = 0.0
        self.last_ang_error = 0.0
        self.dt = 0.05

        # generating star path
        X1 = np.linspace(0, 3, 100)
        Y1 = -(7 / 3) * X1 + 12

        X2 = np.linspace(3, 10, 100)
        Y2 = np.array([5] * 100)

        X3 = np.linspace(10, 4, 100)
        Y3 = (5 / 6) * X3 - (10 / 3)

        X4 = np.linspace(4, 7, 100)
        Y4 = -(3) * X4 + 12

        X5 = np.linspace(7, 0, 100)
        Y5 = -(4 / 7) * X5 - 5

        X6 = np.linspace(0, -7, 100)
        Y6 = (4 / 7) * X6 - 5

        X7 = np.linspace(-7, -4, 100)
        Y7 = 3 * X7 + 12

        X8 = np.linspace(-4, -10, 100)
        Y8 = -(5 / 6) * X8 - (10 / 3)

        X9 = np.linspace(-10, -3, 100)
        Y9 = np.array([5] * 100)

        X10 = np.linspace(-3, 0, 100)
        Y10 = (7 / 3) * X10 + 12

        self.X = np.concatenate([X1, X2, X3, X4, X5, X6, X7, X8, X9, X10])
        self.Y = np.concatenate([Y1, Y2, Y3, Y4, Y5, Y6, Y7, Y8, Y9, Y10])

        self.run()

    def callback(self, data):
        self.x_curr = data.pose.pose.position.x
        self.y_curr = data.pose.pose.position.y
        orientation = data.pose.pose.orientation
        _, _, self.ang_curr = tf.transformations.euler_from_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )

    def euclidean_dist(self, x1, x2, y1, y2):
        dx = x2 - x1
        dy = y2 - y1
        distance = math.sqrt(dx ** 2 + dy ** 2)
        return distance

    def find_goal(self):
        curr_min = math.inf
        curr_x = 0
        curr_y = 0
        min_idx = -1

        for i in range(len(self.X)):
            diff_ang = float("{:.2f}".format(np.arctan2((self.Y[i] - self.y_curr), (self.X[i] - self.x_curr))))
            if self.ang_curr > 0:
                if (self.ang_curr - math.pi) < diff_ang < self.ang_curr:
                    sign = -1

                else:
                    sign = +1


            else:
                if  self.ang_curr < diff_ang < (self.ang_curr + math.pi):
                    sign = +1

                else:
                    sign = -1

            diff_ang = sign * (math.pi - abs(abs(self.ang_curr - diff_ang) - math.pi))
            if -math.pi / 2 < diff_ang < math.pi / 2:
                curr_dist = self.euclidean_dist(self.x_curr, self.X[i], self.y_curr, self.Y[i])
                if abs(self.epsilon) < curr_dist < curr_min:
                    curr_min = curr_dist
                    min_idx = i
                    curr_x = self.X[i]
                    curr_y = self.Y[i]

        if min_idx == -1:
            for i in range(len(self.X)):
                diff_ang = float("{:.2f}".format(np.arctan2((self.Y[i] - self.y_curr), (self.X[i] - self.x_curr))))
                if self.ang_curr > 0:
                    if (self.ang_curr - math.pi) < diff_ang < self.ang_curr:
                        sign = -1

                    else:
                        sign = +1

                else:
                    if self.ang_curr < diff_ang < (self.ang_curr + math.pi):
                        sign = +1

                    else:
                        sign = -1

                diff_ang = sign * (math.pi - abs(abs(self.ang_curr - diff_ang) - math.pi))
                curr_dist = self.euclidean_dist(self.x_curr, self.X[i], self.y_curr, self.Y[i])
                if abs(self.epsilon) < curr_dist < curr_min :
                    if diff_ang > 0.1:
                        curr_min = curr_dist
                        min_idx = i
                        curr_x = self.X[i]
                        curr_y = self.Y[i]

        self.x_goal = curr_x
        self.y_goal = curr_y
        self.goal_orientation = float("{:.2f}".format(
            np.arctan2((self.y_goal - self.y_curr), (self.x_goal - self.x_curr))
        ))

    def PID(self, linear_err, angular_err):

        # linear PID controller
        x_error = linear_err
        P_lin = self.Kp_lin * x_error
        self.I_lin += x_error * self.dt
        I_lin = self.Ki_lin * self.I_lin
        D_lin = self.Kd_lin * (x_error - self.last_x_error) / self.dt
        PID_lin = P_lin + I_lin + D_lin
        self.last_x_error = x_error

        # angular PID controller
        ang_error = angular_err
        P_ang = self.Kp_ang * ang_error
        self.I_ang += ang_error * self.dt
        I_ang = self.Ki_ang * self.I_ang
        D_ang = self.Kd_ang * (ang_error - self.last_ang_error) / self.dt
        PID_ang = P_ang + I_ang + D_ang
        self.last_ang_error = ang_error

        return PID_lin, PID_ang

    def run(self):
        rospy.sleep(1)
        rate = rospy.Rate(1 / self.dt)

        while not rospy.is_shutdown():
            self.find_goal()

            linear_err = self.euclidean_dist(self.x_curr, self.x_goal, self.y_curr, self.y_goal)
            if self.ang_curr > 0:
                if (self.ang_curr - math.pi) < self.goal_orientation < self.ang_curr:
                    sign = -1

                else:
                    sign = +1

            else:
                if self.ang_curr < self.goal_orientation < (self.ang_curr + math.pi):
                    sign = +1

                else:
                    sign = -1

            angular_err = sign * (math.pi - abs(abs(self.ang_curr - self.goal_orientation) - math.pi))

            x, ang = self.PID(linear_err, angular_err)
            twist = Twist()
            twist.linear.x = x
            twist.angular.z = ang
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

    def on_shutdown(self):
        rospy.loginfo('Getting shutdown')
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(1)


if __name__ == "__main__":
    try:
        PID_controller()

    except rospy.ROSInterruptException:
        pass
