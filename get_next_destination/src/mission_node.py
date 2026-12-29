#!/usr/bin/env python3

import random
import math
import rospy
from get_next_destination.srv import GetNextDestination
from get_next_destination.srv import GetNextDestinationResponse

def callback(request):
    while True:
        x = random.randrange(-5, 6)
        y = random.randrange(-5, 6)
        dist = math.sqrt((request.current_x - x) ** 2 + (request.current_y - y) ** 2)

        if dist >= 2.5:
            break

    response = GetNextDestinationResponse()
    response.next_x = x
    response.next_y = y
    return response


def mission():
    rospy.init_node('mission_node', anonymous = True)
    rospy.Service('/get_next_destination', GetNextDestination, callback)
    rospy.spin()


if __name__ == "__main__":
    try:
        mission()

    except rospy.ROSInterruptException:
        pass

