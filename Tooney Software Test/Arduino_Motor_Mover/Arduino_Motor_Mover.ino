#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "SCServo.h"   // Feetech STS bus servo library

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
SCSCL bus; // Serial bus servo controller

#define SERVOMIN 150
#define SERVOMAX 600

// servo bus IDs 0–3
byte busServoID[4] = {1,2,3,4};

float currentAngle[10] = {0};
float targetAngle[10]  = {0};
float speed[10]        = {3,3,3,3, 1.5,2,3,2.5,2,1.8};

int angleToPulse(float angle) {
  return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

void setBusServo(int idx, float angle) {
  bus.WritePos(busServoID[idx], (int)angle, 0); 
}

void updateServos() {
  // update FEETECH servos (0–3)
  for (int i = 0; i < 4; i++) {
    if (abs(targetAngle[i] - currentAngle[i]) > 0.5) {
      if (currentAngle[i] < targetAngle[i]) currentAngle[i] += speed[i];
      else currentAngle[i] -= speed[i];
      setBusServo(i, currentAngle[i]);
    }
  }

  // update PCA9685 servos (4–9)
  for (int i = 4; i <= 9; i++) {
    if (abs(targetAngle[i] - currentAngle[i]) > 0.5) {
      if (currentAngle[i] < targetAngle[i]) currentAngle[i] += speed[i];
      else currentAngle[i] -= speed[i];
      pwm.setPWM(i, 0, angleToPulse(currentAngle[i]));
    }
  }
}

void setup() {
  Serial.begin(115200);

  bus.begin(1000000); // Feetech baud rate
  pwm.begin();
  pwm.setPWMFreq(50);
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

//Matrices (servos 0–3)
    if (input.startsWith("[") && input.endsWith("]")) {
      input.remove(0,1);
      input.remove(input.length()-1);

      int angles[4];
      int idx = 0;

      while (input.length() && idx < 4) {
        int comma = input.indexOf(',');
        if (comma == -1) comma = input.length();
        angles[idx++] = input.substring(0, comma).toInt();
        input = input.substring(comma + 1);
      }

      for (int i = 0; i < 4; i++) targetAngle[i] = angles[i];
      return;
    }

//presets servos 0–9 simultaneously move
    int cmd = input.toInt();

    if (cmd >= 0 && cmd <= 6) {
      switch(cmd) {
        case 0:
          targetAngle[0]=10; targetAngle[1]=30; targetAngle[2]=40; targetAngle[3]=60;
          targetAngle[4]=20; targetAngle[5]=50; targetAngle[6]=70;
          targetAngle[7]=100; targetAngle[8]=120; targetAngle[9]=140;
          break;
        case 1:
          targetAngle[0]=120; targetAngle[1]=90; targetAngle[2]=30; targetAngle[3]=10;
          targetAngle[4]=140; targetAngle[5]=40; targetAngle[6]=90;
          targetAngle[7]=110; targetAngle[8]=20; targetAngle[9]=60;
          break;
      }
    }
  }

  updateServos();
  delay(15);
}
