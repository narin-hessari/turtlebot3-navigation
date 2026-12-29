#!/usr/bin/python3

# ROS
import rospy
from geometry_msgs.msg import Twist
#from turtlebot3_object_tracker.srv import detection  # Import your detection service message type
from turtlebot3_object_tracker.srv import detectionRequest, detection
import math

class Controller:
    def __init__(self) -> None:
        # Use these Twists to control your robot
        self.move = Twist()
        self.move.linear.x = 0.1
        self.freeze = Twist()

        # Proportional control gain.
        self.angular_vel_coef = 1

        # Connect to the human detection service.
        rospy.wait_for_service('detection_service')
        self.detection_service = rospy.ServiceProxy('detection_service', detection)

        # Publish velocity commands.
        self.cmd_vel_pub = rospy.Publisher('/follower/cmd_vel', Twist, queue_size = 10)

    def run(self) -> None:
        try:
            while not rospy.is_shutdown():
                # Request the target position before updating velocity.
                request = detectionRequest()
                request.label = "person"
                response = self.detection_service(request)

                if response.object_found:
                    x_bounding_box = response.x_bounding_box
                    # y_bounding_box = response.y_bounding_box

                    width_image = response.width_image
                    # height_image = response.height_image

                    goal_width = width_image / 2
                    # goal_height = height_image / 2
                    error = goal_width - x_bounding_box
                    angle = math.atan2(error, width_image)
                    self.move.angular.z = self.angular_vel_coef * angle
                    self.cmd_vel_pub.publish(self.move)

                else:
                    self.cmd_vel_pub.publish(self.freeze)
                    rospy.loginfo("freezed")

        except rospy.exceptions.ROSInterruptException:
            pass


if __name__ == "__main__":
    rospy.init_node("controller", anonymous=True)

    controller = Controller()
    controller.run()
