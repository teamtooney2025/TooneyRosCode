from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        
        # Emotion publisher node
        Node(
            package='tooney_2025',
            executable='emotion_pub',
            name='emotion_pub',
            output='screen'
        ),

        # Arduino control subscriber node
        Node(
            package='tooney_2025',
            executable='arduino_control',
            name='arduino_control',
            output='screen'
        ),

    ])
