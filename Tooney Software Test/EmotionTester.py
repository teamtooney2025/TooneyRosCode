import serial
import time

# -----------------------------
# CONFIGURE THIS
# -----------------------------
SERIAL_PORT = "/dev/ttyACM0"   # Change if needed
BAUD_RATE = 9600
# -----------------------------

def main():
    print("Opening serial...")
    arduino = serial.Serial(SERIAL_PORT, BAUD_RATE)
    time.sleep(2)  # Let Arduino boot/reset

    print("\nReady!")
    print("Press keys 0–9 to send an emotion ID.")
    print("Press q to quit.\n")

    while True:
        key = input("Enter emotion ID (0–9) or q: ").strip()

        if key.lower() == "q":
            print("Exiting.")
            break

        # Validate input
        if not key.isdigit() or not (0 <= int(key) <= 9):
            print("Invalid input — press 0–9 or q.")
            continue

        emotion_id = int(key)

        # Send a single byte
        arduino.write(bytes([emotion_id]))

        print(f"Sent: {emotion_id}")

    arduino.close()


if __name__ == "__main__":
    main()
