#this is a publisher that takes emotion data and publishes them as a string, that then gets interpreted by arduino_control to express an emotion.

import cv2
import rclpy
import os
from deepface import DeepFace
from rclpy.node import Node

from std_msgs.msg import String, Int64

#Tells code not to use GPU (for future expansion, unless continue with laptops)
os.environ["CUDA_VISIBLE_DEVICES"] = "" #this makes it so the CPU is used, for use in the raspberry pi, but you can set it the the GPU # (probably 1 or 0) to use the GPU

class emote(Node):

    def __init__(self):
        super().__init__('emote')
        self.publisher_ = self.create_publisher(Int64, 'emote', 10)
        timer_period = 1/30 # seconds, esentially frequency of data collection and sending
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.expression = {"happy": 1, "sad": 2,  "surprise": 3, "angry": 4, "neutral": 5, "fear": 6, "disgust": 7} #no longer using 6 & 7, but they both prompt the sure to try again
        #angry becomes confusion, and sadness becomes interest

        # Load face cascade classifier
        self.face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')

        # Start capturing video
        self.cap = cv2.VideoCapture(2) #make this zero for default camera, but 2 for next (i think. it may depend on what the computer classifies camera 0,1, and 2 as)
        if not self.cap.isOpened():
            self.get_logger().error("Cannot open webcam")

    def get_largest_face(self, faces): #categorizes all the bounding box frames seen, and singles out the largest frame area
        if len(faces) == 0:
            return None
        largest_face = max(faces, key=lambda rect: rect[2] * rect[3])
        return largest_face

    def timer_callback(self):
        # Capture frame-by-frame
        ret, frame = self.cap.read()

        # Convert frame to grayscale
        if ret:
            gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # Convert grayscale frame to RGB format
            # rgb_frame = cv2.cvtColor(gray_frame, cv2.COLOR_GRAY2RGB) #didnt work for us, but it's in here if needed or wanted. use at your own risk

            # Detect faces in the frame, replace grey_frame with rgb_frame if you want color pictures
            faces = self.face_cascade.detectMultiScale(gray_frame, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))

        if len(faces) == 0:
            cv2.imshow('Real-time Emotion Detection', frame)
            cv2.waitKey(1)
            return

        # Focus on the largest bounding box frame
        largest_face = self.get_largest_face(faces)
        x, y, w, h = largest_face
        face_roi = frame[y:y + h, x:x + w]

        try: #this is where the detection magic happens
            result = DeepFace.analyze(face_roi, actions=['emotion'], enforce_detection=False)
            emotion = result[0]['dominant_emotion']
            emotion_id = self.expression.get(emotion, 0) #this categorizes the numbers and assigns a value from the string output of emotion
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.putText(frame, emotion, (x, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)

            # Publish emotion ID
            msg = Int64()
            msg.data = emotion_id
            self.publisher_.publish(msg)

        except Exception as e: #error handling
            self.get_logger().error(f"Error analyzing face: {e}")

        cv2.imshow('Real-time Emotion Detection', frame)
        cv2.waitKey(1)


    def emote_node(self):
        self.cap.release()
        cv2.destroyAllWindows()


def main(args=None): #publishes messages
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


#----------------------TO-DO-----------------------------------------------------
    # See if its possible to get this all to run on a Raspberry Pi or some other computer board (IT NEEDS TO RUN ROS 2!)
    # figure out how to send separate messages for bounding box position in the frame, to get the robot to face the person
    # Get TF2 Working for neck if that will be done later
    # Maybe make some kind of subscriber for sound? or other functions?