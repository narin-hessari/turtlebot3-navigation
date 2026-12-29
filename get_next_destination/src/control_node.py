#!/usr/bin/env python3

import tf
import math
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from get_next_destination.srv import GetNextDestination
from get_next_destination.srv import GetNextDestinationRequest


class controller:

    def __init__(self):
        self.current_x = 0.0
        self.current_y = 0.0
        self.angular_vel = 0.5
        self.translation_thres = 0.1
        self.rotate_thres = 0.01
        self.try_num = 0
        self.max_try_num = 5
        self.error = []
        rospy.init_node('control_node')
        self.move_vel = rospy.get_param('~move_vel')
        self.pub_cmd_vel = rospy.Publisher('/cmd_vel', Twist, queue_size = 10)
        self.destination_service = rospy.ServiceProxy('get_next_destination', GetNextDestination)
        rospy.Subscriber('/odom', Odometry, self.callback)
        self.run()


    def callback(self, data):
        self.current_x = data.pose.pose.position.x
        self.current_y = data.pose.pose.position.y


    def run(self):
        rospy.sleep(1)
        while self.try_num < self.max_try_num:
            next_x, next_y = self.getting_destination()
            self.rotation(next_x, next_y)
            self.translation(next_x, next_y)
            self.try_num += 1

        error_mean = sum(self.error) / self.max_try_num
        rospy.loginfo(f"\nError's mean is: {error_mean}")


    def getting_destination(self):
        request = GetNextDestinationRequest()
        request.current_x = self.current_x
        request.current_y = self.current_y
        response = self.destination_service(request)
        rospy.loginfo(f"Robot's next destination is: ({response.next_x}, {response.next_y}) .")
        return response.next_x, response.next_y


    def rotation(self, x_destination, y_destination):
        while True:
            angle_to_dest = math.atan2(y_destination - self.current_y, x_destination - self.current_x)

            if abs(angle_to_dest - self.get_heading()) < self.rotate_thres:
                rospy.loginfo(math.degrees(angle_to_dest - self.get_heading()))
                self.pub_cmd_vel.publish(Twist())
                rospy.sleep(1)
                rospy.loginfo(math.degrees(self.get_heading()))
                break

            else:
                self.publish_twist(0, self.angular_vel)

        #rospy.loginfo("Robot's rotation is done.")


    def translation(self, x_destination, y_destination):
        last_distance = math.inf
        self.publish_twist(0, 0)

        while True:

            new_distance = math.sqrt((x_destination - self.current_x) ** 2 + (y_destination - self.current_y) ** 2)
            if last_distance < new_distance or new_distance < self.translation_thres:
                self.publish_twist(0, 0)
                self.error.append(new_distance)
                rospy.sleep(1)
                break

            else:
                self.publish_twist(self.move_vel, 0)
                last_distance = new_distance
                rospy.sleep(0.5)

        #rospy.loginfo("Robot's translation is done.")


    def publish_twist(self, linear, angular):
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.pub_cmd_vel.publish(twist)


    def get_heading(self):
        data = rospy.wait_for_message("/odom", Odometry)
        orientation = data.pose.pose.orientation
        roll, pitch, yaw = tf.transformations.euler_from_quaternion((orientation.x, orientation.y, orientation.z, orientation.w))
        return yaw


if __name__ == "__main__":
    try:
        controller()

    except rospy.ROSInterruptException:
        pass
