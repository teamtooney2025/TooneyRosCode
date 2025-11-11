#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// PCA9685 servo indices for your rig
const int servoStart = 4;
const int servoEnd   = 9;

#define SERVOMIN 150
#define SERVOMAX 600

float currentAngle[10] = {0};
float targetAngle[10]  = {0};
float speed[10]        = {5,5,5,5,5,5,5,5,5,5};

int angleToPulse(float angle) {
  return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

void updateServos() {
  for (int i = servoStart; i <= servoEnd; i++) {
    if (abs(targetAngle[i] - currentAngle[i]) > 0.5) {
      if (currentAngle[i] < targetAngle[i]) currentAngle[i] += speed[i];
      else currentAngle[i] -= speed[i];
      pwm.setPWM(i, 0, angleToPulse(currentAngle[i]));
    }
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.startsWith("[") && input.endsWith("]")) {
      // matrix received, but we're ignoring it in this version
      return;
    }

    int cmd = input.toInt();
    if (cmd >= 0 && cmd <= 6) {
      switch(cmd) {
        case 0:
          targetAngle[4]=10; targetAngle[5]=20; targetAngle[6]=30;
          targetAngle[7]=40; targetAngle[8]=60; targetAngle[9]=90;
          break;
        case 1:
          targetAngle[4]=100; targetAngle[5]=50; targetAngle[6]=10;
          targetAngle[7]=140; targetAngle[8]=80; targetAngle[9]=20;
          break;
        case 2:
          targetAngle[4]=90; targetAngle[5]=90; targetAngle[6]=90;
          targetAngle[7]=90; targetAngle[8]=90; targetAngle[9]=90;
          break;
      }
    }
  }

  updateServos();
  delay(20);
}
