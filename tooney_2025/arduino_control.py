# #This is a subscriber, that subscribes to both the centroid_pub and the emotion_pub and translate them into arduino motor commands. This uses a switch case to then send messages to the arduino to control the motors this is donr by Matrices??


# Recieve publisher message, and save it as emotion_id
        
# arduino.write(bytes([emotion_id]))

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Int64
from geometry_msgs import Point
import serial
import time

class EmotionSubscriber(Node):
    def __init__(self):
        super().__init__('emotion_subscriber')
        self.subscription1 = self.create_subscription(
            Int64,
            '/emote',
            self.arduino_handler,
            10)
        self.subscription1

        # self.subscription2 = self.create_subscription(
        #     Point,
        #     '/centroid',
        #     self.arduino_handler,
        #     10)
        # self.subscription2

        self.arduino = serial.Serial("/dev/ttyACM0", 9600)
        time.sleep(2)
        self.get_logger().info("Connected to Arduino")

    def arduino_handler(self,msg):
        emotion_id = 1
        self.arduino.write(bytes([emotion_id]))

    # def centroid_handler(self,msg) # fill this out to get the neck to move, its a point datatype, with an x,y,z (only x,y is filled out, unsure if it is a matrix)
    # get the xy coords
    # get screen size,
    # if it's not at the middle of the frame, get neck motors to move until the centroid point is in the middle of the frame

def main(args=None):
    rclpy.init(args=args)

    emotion_subscriber = EmotionSubscriber()

    rclpy.spin(emotion_subscriber)

    #this next part is needed to switch betwwen getting the centroid data to move the neck or the emotion data to emote the face
    # switch = True
    # if switch == True:
    #     switch = False
    # else:
    
    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    emotion_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
