#this is a publisher, that publishes centroid data that the arduino_control.py translates into motor control data to center the camera on a face
#Currently not in use, but works for the most part. may need to work in conjugation with ROS 2 TF2 or TF to do the forward kinematics for the neck if one is made

import cv2
import rclpy
import os
import numpy
from deepface import DeepFace
from rclpy.node import Node

from geometry_msgs.msg import Point
#Tells code not to use GPU (for future expansion, unless continue with laptops)
os.environ["CUDA_VISIBLE_DEVICES"] = "" #sets the processor to be the CPU. Set to 0 or 1 to use GPU

class emote(Node):

    def __init__(self):
        super().__init__('centroid')
        self.publisher_ = self.create_publisher(Point, 'centroid', 10) #Publish the /centroid topic
        timer_period = 1/30 # seconds (frequency of publishing)
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # Load face cascade classifier
        self.face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml') #loads the emotion recognition model
        
        # Start capturing video
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("Cannot open webcam")

    def get_largest_face(self, faces): #gets the largest face in the frame and focuses on that
        # print(f"Size of array, before: {faces.shape[0]}") #for debugging

        # Filter faces by area
        areas = faces[:, 2] * faces[:, 3]
        valid = areas >= 20000
        faces = faces[valid]

        # print(f"Size of array, after: {faces.shape[0]}") #for debugging

        if faces.shape[0] == 0:
            return None

        largest_face = max(faces, key=lambda rect: rect[2] * rect[3])
        return largest_face
    
    def get_face_centroid(self, largest_face, frame): #this finds the centroid of the bounding box
        if largest_face is not None:
            (x, y, w, h) = largest_face
            cx = x + w // 2
            cy = y + h // 2

            # # Draw the bounding box and centroid
            # # cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2) #in case you want the bounding box to be shown
            cv2.circle(frame, (cx, cy), 5, (0, 255, 0), -1)

            # # print(f"Centroid: ({cx}, {cy})") #for debugging
            return (cx,cy)
        else:
            return None


    def timer_callback(self):
        # Capture frame-by-frame
        ret, frame = self.cap.read()

        # Convert frame to grayscale
        if ret:
            gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # Convert grayscale frame to RGB format
            # rgb_frame = cv2.cvtColor(gray_frame, cv2.COLOR_GRAY2RGB) #not necessary, but it's in here if needed

            # Detect faces in the frame
            faces = self.face_cascade.detectMultiScale(gray_frame, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))

        if len(faces) == 0:
            cv2.imshow('Real-time Emotion Detection', frame)
            cv2.waitKey(1)
            return

        # Focus on the largest face
        largest_face = self.get_largest_face(faces)
        centroid = self.get_face_centroid(largest_face, frame)
        if largest_face is not None:
            (x, y, w, h) = largest_face
        #     face_roi = frame[y:y + h, x:x + w]

            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)

            # Publish Centroid data
            msg = Point() #data type
            msg.x = float(centroid[0]) #centroid variable x
            msg.y = float(centroid[1]) #centroid variable y
            self.publisher_.publish(msg)

        cv2.imshow('Real-time Emotion Detection', frame)
        cv2.waitKey(1)


    def emote_node(self):
        self.cap.release()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = emote()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

    #-----------------------------TO-DO------------------------
    # get a neck working
    # Use this to make the neck turn to a subject.
    # in arduino_control make a switch case to listen to either /centroid or /emote, depending on whether the participant is in the middle of the frame
    # make the neck motors move depending on where the centroid is in the frame