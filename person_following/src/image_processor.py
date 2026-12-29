#!/usr/bin/python3

# Python
import copy

# Object detection
import cv2
import numpy as np
from ultralytics import YOLO
from ultralytics.yolo.utils.plotting import Annotator
from ultralytics.yolo.engine.results import Results

# ROS
import rospy
from sensor_msgs.msg import Image
from turtlebot3_object_tracker.srv import detectionResponse, detection


class ImageProcessor:
    def __init__(self) -> None:
        # Image message
        self.image_msg = Image()

        self.image_res = 240, 320, 3 # Camera resolution: height, width
        self.image_np = np.zeros(self.image_res) # The numpy array to pour the image data into

        # Subscribe to the robot camera.
        # NOTE: Make sure you use the provided listener for this subscription
        self.camera_subscriber = rospy.Subscriber('/follower/camera/image', Image, self.camera_listener)

        # Load the YOLO detector.
        self.model: YOLO = YOLO('yolov5s.pt')
        self.boxed = None

        # Store the latest detection results.
        #####################################################################3
        # self.results: Results = None

        self.cv2_frame_size = 400, 320
        cv2.namedWindow("robot_view", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("robot_view", *self.cv2_frame_size)

        # Expose person detections through a ROS service.
        self.human_detection_server = rospy.Service('detection_service', detection, self.service_callback)

        self.update_view()


    def service_callback(self, request):
        self.label = request.label
        self.results = self.model(self.image_np)
        result = self.results[0]
        object_found = False
        self.boxed = None

        for i in self.results:
            if len(i.boxes.xyxy) == 0 or i.names is None:
                continue

            if self.label == i.names[0]:
                object_found = True
                box = i.boxes
                self.boxed = box.xyxy[0].tolist()

        response = detectionResponse()

        if object_found and self.boxed is not None:
            response.object_found = object_found

            # x1, y1, x2, y2 = [round(x) for x in self.boxed]
            x1, y1, x2, y2 = map(round, self.boxed)


            response.width_image = self.image_res[0]
            response.height_image = self.image_res[1]

            response.width_bounding_box = x2 - x1
            response.height_bounding_box = y2 - y1

            response.x_bounding_box = (x1 + x2) / 2
            response.y_bounding_box = (y1 + y2) / 2

        return response


    def camera_listener(self, msg: Image):
        self.image_msg.data = copy.deepcopy(msg.data)


    def update_view(self):
        try:
            while not rospy.is_shutdown():
                if len(self.image_msg.data) == 0: # If there is no image data
                    continue

                # Convert binary image data to numpy array
                self.image_np = np.frombuffer(self.image_msg.data, dtype=np.uint8)
                self.image_np = self.image_np.reshape(self.image_res)

                frame = copy.deepcopy(self.image_np)

                # Draw detection boxes on the camera frame.
                annotator = Annotator(frame, line_width = 1, font_size = 1)
                if self.boxed:
                    annotator.box_label(box= self.boxed, color=(255,0,0), txt_color=(255,255,255))

                cv2.imshow("robot_view", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                # cv2.imshow("robot_view",cv2.cvtColor(annotator.result(), cv2.COLOR_RGB2BGR))
                cv2.waitKey(1)

        except rospy.exceptions.ROSInterruptException:
            pass


if __name__ == "__main__":
    rospy.init_node("image_processor", anonymous=True)

    rospy.on_shutdown(cv2.destroyAllWindows)

    image_processor = ImageProcessor()

    rospy.spin()
