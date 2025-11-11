import rclpy
from rclpy.node import Node
from collections import Counter
from std_msgs.msg import Int64
# from geometry_msgs.msg import Point
import serial
import time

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

        # Uncomment if you later want centroid control
        # self.subscription2 = self.create_subscription(
        #     Point,
        #     '/centroid',
        #     self.centroid_handler,
        #     10)
        # self.subscription2

        # Initialize Arduino serial connection
        
        self.arduino = serial.Serial("/dev/ttyACM0", 9600)
        time.sleep(2)
        self.get_logger().info("Connected to Arduino")

        self.emotion_counts = Counter()  # Count occurrences
        self.start_time = time.time()
        self.active = True
        self.last_process_time = 0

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
            self.emotion_counts[emotion_raw] += 1  # Count frequency

        # Check if 3 seconds have passed
        if time.time() - self.start_time >= 3:
            if self.emotion_counts:
                # Get the most frequent emotion (mode)
                emotion_id = self.emotion_counts.most_common(1)[0][0]
                self.arduino.write(bytes([emotion_id]))
                self.get_logger().info(f"Sent most frequent emotion {emotion_id} to Arduino.")
            else:
                self.get_logger().info("No valid emotion data this cycle.")

            # Reset for next round
            self.emotion_counts.clear()
            self.active = False
            self.wait_for_arduino_done()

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

        # Pause for 6 seconds before resuming data collection
        self.get_logger().info("Pausing data collection for 6 seconds...")
        time.sleep(6)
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
