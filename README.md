<<<<<<< HEAD
=======
Hello! If you are reading this, you are our successor. Sorry, but I'm not a coder. Some of this was made in conjunstion with ChatGPT, and I'm not proud of it. I had limited time, and limited knowledge. I did try to do as much as I could by my self, but I digress:

The code contained in here is as follows:

emotion_pub: 
   This is the main publisher that sends out emotion data that comes from an AI facial expression detection model linked below. I modified it to work as a ROS publisher. this publishes an Integer ROS 2 message type, that will later on get interpreted and turned into Wonk-e's facial expression

centroid_pub: 
   This publishes centroid data as a ROS 2 Point message type, with X,Y(&Z) coordinates within the overall video frame, so that the robot can use its neck (probably using TF2) to move the camera so the subject's face is within frame.

arduino_control: 
   This should be a double subscriber. For now this subscriber only subscribes to the /emote topic, but my vision is that this uses a switch case to switch between centering a face in frame, and capturing emotion data using the /centroid and /emote topics respectively. so, it starts looking for a face using data from the /centroid topic, centers it, switches a boolean or something so that the subscriber then begins to listen to the /emote topic, plays a facial expression animation, and switches back to looking for andf centering a face with/ centroid.

   In reality, all it does is subscribe to /emote, and listens to /emote for a period of 3 seconds (can be changed) and gathers integers it got from the topic, and then takes the mode of those integers, to discern what emotion it sees. It then sends that to the arduino_mini_mover code via serial communication, and 


>>>>>>> 78b32bd (Save local changes before pulling)

AI facial expression detection model:
https://github.com/manish-9245/Facial-Emotion-Recognition-using-OpenCV-and-Deepface

If there is any questions, and any way I can help, please reach out by email at nserle23@ymail.com (yes, ymail)
