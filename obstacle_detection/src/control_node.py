#!/usr/bin/env python3

import rospy
import math
from obstacle_detection.msg import closest_obstacle
from geometry_msgs.msg import Twist

nearest_obstacle = None

def controll():
    global nearest_obstacle
    state = 'GO'
    twist = Twist()
    twist.linear.x = 0.4
    twist.angular.z = 0.0
    rospy.init_node('control_node')
    rospy.Subscriber('ClosestObstacle', closest_obstacle, callback)
    pub_velocity = rospy.Publisher('/cmd_vel', Twist, queue_size = 10)

    while not rospy.is_shutdown():

        if nearest_obstacle is None:
            twist.linear.x = 0.4
            twist.angular.z = 0.0

        elif (math.pi/2 >= abs(nearest_obstacle.direction) or 3/2 * math.pi <= abs(nearest_obstacle.direction)):
            if nearest_obstacle.distance < 2:
                twist.linear.x = 0.0
                if 0 < nearest_obstacle.direction:
                    twist.angular.z = 0.5

                else:
                    twist.angular.z = -0.5

        else:
            twist.linear.x = 0.4
            twist.angular.z = 0.0

        pub_velocity.publish(twist)
        rospy.sleep(1)


def callback(data):
    global nearest_obstacle
    nearest_obstacle = data


if __name__ == '__main__':
    try:
        controll()

    except rospy.ROSInterruptException:
        pass
