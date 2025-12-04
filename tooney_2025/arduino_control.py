import rclpy
from rclpy.node import Node
from collections import Counter
from std_msgs.msg import Int64
# from geometry_msgs.msg import Point
from ament_index_python.packages import get_package_share_directory
import serial
import os
import time
from playsound import playsound
import threading

class CameraSubscriber(Node):
    def __init__(self):
        super().__init__('emotion_subscriber')

        # Subscribe to emotion topic
        self.subscription1 = self.create_subscription(
            Int64,
            '/emote',
            self.arduino_handler,
            10)
        self.subscription1

        # Uncomment if you later want centroid control. Still needs a switch case in this code, to change the behavior of the arduino, to move the neck or the face
        # self.subscription2 = self.create_subscription(
        #     Point,
        #     '/centroid',
        #     self.centroid_handler,
        #     10)
        # self.subscription2

        # Initialize Arduino serial connection
        pkg_dir = get_package_share_directory("tooney_2025")
        self.sound_dir = os.path.join(pkg_dir, "sounds")
        
        self.arduino = serial.Serial("/dev/ttyACM1", 9600)
        time.sleep(2)
        self.get_logger().info("Connected to Arduino")

        self.emotion_counts = Counter()  # Count emotion number occurrences to find the mode emotion
        self.start_time = time.time()
        self.active = True
        self.last_process_time = 0
        self.emotion_id = 5
        self.lock = threading.Lock()

    def arduino_handler(self, msg):
        current_time = time.time()

        # Throttle processing to avoid overload
        if current_time - self.last_process_time < 0.05:
            return
        self.last_process_time = current_time

        if not self.active:
            return

        emotion_raw = msg.data
        if 0 <= emotion_raw < 8:
            with self.lock:
                self.emotion_counts[emotion_raw] += 1 
 
        # Check if 3 seconds have passed
        if time.time() - self.start_time >= 3:
            if self.emotion_counts:
                # Get the most frequent emotion (mode)
                self.emotion_id = self.emotion_counts.most_common(1)[0][0]
                if self.emotion_id == 1:
                    self.BeepBoop("happy.mp3")
                elif self.emotion_id == 2:
                    self.BeepBoop("interest.mp3")
                elif self.emotion_id == 3:
                    self.BeepBoop("surprise.mp3")
                elif self.emotion_id == 4:
                    self.BeepBoop("curious.mp3")
                elif self.emotion_id == 5:
                    self.BeepBoop("neutral.mp3")
                else:
                    self.BeepBoop("one_more_time.mp3")
                
                self.arduino.write(bytes([self.emotion_id]))
                self.get_logger().info(f"Sent most frequent emotion {self.emotion_id} to Arduino.")
            else:
                self.get_logger().info("No valid emotion data this cycle.")
                #self.arduino.write(bytes(1))

            # Reset for next round
            with self.lock:
                self.emotion_counts.clear()
            self.active = False
            self.wait_for_arduino_done()

    def BeepBoop(self, sound_file): #handles the sounds the fella makes. maybe make this a separate node later?
        threading.Thread(target=playsound, args=(os.path.join(self.sound_dir, sound_file),), daemon=True).start()

    def wait_for_arduino_done(self):
        self.get_logger().info("Waiting for Arduino to finish animation...")

        start_wait = time.time()
        while True:
            if self.arduino.in_waiting > 0:
                response = self.arduino.readline().decode('utf-8').strip().lower()
                if response == "done":
                    self.get_logger().info("Arduino animation complete.")
                    break

            # Safety timeout (10 seconds)
            if time.time() - start_wait > 10:
                self.get_logger().warn("Arduino did not respond with 'done' in time.")
                break

            time.sleep(0.1)

        # Pause for 3 seconds before resuming data collection
        self.get_logger().info("Pausing data collection for 3 seconds...")
        time.sleep(3)
        self.resume_collection()

    def resume_collection(self):
        self.active = True
        self.start_time = time.time()
        self.get_logger().info("Resumed emotion data collection.")


    # Placeholder for when centroid data is re-enabled
    # def centroid_handler(self, msg):
    #     pass


def main(args=None):
    rclpy.init(args=args)
    camera_subscriber = CameraSubscriber()
    rclpy.spin(camera_subscriber)
    camera_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

#------------------------------------TO-DO-----------------------------------------
# make this code be a double subscriber so that it handles all arduino movement
# make a separate subscriber for sounds?
