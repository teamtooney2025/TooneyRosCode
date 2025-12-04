import os
import csv
import time
from collections import Counter
import cv2
from deepface import DeepFace
# import serial

# Disable GPU
os.environ["CUDA_VISIBLE_DEVICES"] = ""

# Setup CSV file
csv_filename = "emotion_log.csv"
if not os.path.exists(csv_filename):
    with open(csv_filename, mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Timestamp", "Emotion", "Count", "Percentage"])

# Load face cascade
face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')

# Capture video
cap = cv2.VideoCapture(2)

# arduino = serial.Serial("/dev/ttyACM0", 9600)
# time.sleep(2)

collecting = False
start_time = None
emotions = []

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    rgb_frame = cv2.cvtColor(gray_frame, cv2.COLOR_GRAY2RGB)

    faces = face_cascade.detectMultiScale(gray_frame, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))

    # --- Filter to only the largest detected face ---
    if len(faces) > 0:
        # Sort faces by area (width * height) descending
        faces = sorted(faces, key=lambda f: f[2] * f[3], reverse=True)
        # Keep only the largest one
        faces = [faces[0]]

    for (x, y, w, h) in faces:
        face_roi = rgb_frame[y:y + h, x:x + w]
        result = DeepFace.analyze(face_roi, actions=['emotion'], enforce_detection=False)
        emotion = result[0]['dominant_emotion']

        if collecting:
            emotions.append(emotion)

        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
        cv2.putText(frame, emotion, (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)

    cv2.imshow('Real-time Emotion Detection', frame)
    key = cv2.waitKey(1) & 0xFF

    # Press 's' to start collection
    if key == ord('s') and not collecting:
        collecting = True
        start_time = time.time()
        emotions = []
        print("Started collecting emotions for 2 seconds...")

    # Stop after 2 seconds
    if collecting and (time.time() - start_time >= 2):
        collecting = False
        print("=== Emotion Analysis Results ===")

        timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
        with open(csv_filename, mode='a', newline='') as file:
            writer = csv.writer(file)

            if emotions:
                total = len(emotions)
                counts = Counter(emotions)
                for emo, count in counts.items():
                    percentage = (count / total) * 100
                    print(f"{emo}: {count} times ({percentage:.2f}%)")
                    writer.writerow([timestamp, emo, count, f"{percentage:.2f}%"])
                print(f"Total detections: {total}")
            else:
                print("No emotions detected in the 2-second window.")
                writer.writerow([timestamp, "None", 0, "0%"])
        print("Results saved to emotion_log.csv")
        print("================================")

    if key == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
