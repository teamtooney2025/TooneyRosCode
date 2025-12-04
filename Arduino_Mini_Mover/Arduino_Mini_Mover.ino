/*When I wrote this code, only God and I understood what I did. Now only God knows.

This is a mess, and Wonk-e jitters at low speed, among many issues, and it bothers me I cannot control motor speed.
I am also 100% sure if someone who knows what they're doing looks at this, they will have a stroke.

That being said, Below is software that animates Wonk-e.*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

const int servoStart = 1;
const int servoEnd   = 6;

#define SERVOMIN 150
#define SERVOMAX 600

float currentAngle[6] = {0};   // current servo positions
float targetAngle[6]  = {0};   // target servo positions
float speed[6]        = {2,2,2,2,2,2}; // speed per servo

//sequence control
int seqStep = 0;               // current step in sequence
unsigned long lastStepTime = 0;
unsigned long stepDelay = 500; // ms between steps
const int MAX_STEPS = 10;      // max steps per servo

float sequences[6][MAX_STEPS]; // working copy of current sequence
int sequenceLengths[6];        // actual lengths per servo
bool sequenceRunning = false;  // true if an emotion sequence is active
byte currentCmd = 0;           // which emotion is currently running

//Sequences

//happy animation
float happy0[]   = {110, 70, 110, 70, 90}; //left antennae
float happy1[]   = {0}; //left eye
float happy2[]   = {80, 80, 80, 80, 80, 90}; //left eyebrow
float happy3[]   = {100, 100, 100, 100, 100, 90}; //right eyebrow
float happy4[]   = {0}; //right eye
float happy5[]   = {110, 70, 110, 70, 90}; //right antennae


//interest animation
float sad0[]     = {100, 100, 100, 100, 90};
float sad1[]     = {0};
float sad2[]     = {80, 80, 80, 80, 90};
float sad3[]     = {100, 100, 100, 100, 90};
float sad4[]     = {0};
float sad5[]     = {80, 80, 80, 80, 90};

//surprise animation
float surprise0[]     = {80, 70, 80, 70, 80, 70, 80, 70, 90};
float surprise1[]     = {90};
float surprise2[]     = {80, 80, 80, 80, 80, 80, 80, 80, 90};
float surprise3[]     = {100, 100, 100, 100, 100, 100, 100, 100, 90};
float surprise4[]     = {90};
float surprise5[]     = {110, 120, 110, 120, 110, 120, 110, 120, 90};

//curious animation
float angry0[]     = {90, 95, 90, 95, 90};
float angry1[]     = {90};
float angry2[]     = {80, 80, 80, 80, 90};
float angry3[]     = {90, 90, 90, 90, 90};
float angry4[]     = {90};
float angry5[]     = {85, 90, 85, 90, 90};

// Start a sequence for all 6 servos
void startSequence(float *seqs[6], int lengths[6], unsigned long delayTime, byte cmd) {
  for (int i=0; i<6; i++) {
    sequenceLengths[i] = lengths[i];
    for (int s=0; s<lengths[i]; s++) sequences[i][s] = seqs[i][s];
    // pad remaining steps with last value
    for (int s=lengths[i]; s<MAX_STEPS; s++) sequences[i][s] = sequences[i][lengths[i]-1];
    targetAngle[i] = sequences[i][0]; // set first step
  }
  seqStep = 0;
  stepDelay = delayTime;
  lastStepTime = millis();
  sequenceRunning = true;
  currentCmd = cmd;
}

// Advance the sequence based on time
void updateSequence() {
  if (!sequenceRunning) return;

  unsigned long now = millis();
  if (now - lastStepTime >= stepDelay) {
    seqStep++;
    bool allFinished = true;

    for (int i=0; i<6; i++) {
      if (seqStep < sequenceLengths[i]) {
        targetAngle[i] = sequences[i][seqStep];
        allFinished = false;
      } else {
        targetAngle[i] = sequences[i][sequenceLengths[i]-1]; // hold last step
      }
    }

    lastStepTime = now;

    if (allFinished) {
      sequenceRunning = false;
      Serial.println("done"); // print after all servos finish
    }
  }
}

// Convert angle to PWM pulse
int angleToPulse(float angle) {
  return SERVOMIN + (SERVOMAX - SERVOMIN) * angle / 180.0;
}

// Smoothly move servos towards target
void updateServos() {
  for (int i = 0; i < 6; i++) {
    float diff = targetAngle[i] - currentAngle[i];
    if (abs(diff) > 0.5) {
      if (diff > 0) currentAngle[i] += min(diff, speed[i]);
      else currentAngle[i] -= min(-diff, speed[i]);
    } else {
      currentAngle[i] = targetAngle[i];
    }
    pwm.setPWM(i + 1, 0, angleToPulse(currentAngle[i]));
  }
}

void setup() {
  Serial.begin(9600);
  pwm.begin();
  pwm.setPWMFreq(50);

  for (int i=0; i<6; i++) {
    currentAngle[i] = 90;
    targetAngle[i] = 90;
    pwm.setPWM(i+1, 0, angleToPulse(currentAngle[i]));
  }
}

void loop() {
  // Check for serial input if no sequence running
  if (!sequenceRunning && Serial.available()) {
    byte cmd = Serial.read();

    switch(cmd) {
      case 1: { // Happy
        float *seqs[6] = {happy0, happy1, happy2, happy3, happy4, happy5};
        int lengths[6]  = {5,6,6,6,6,5}; // variable lengths
        startSequence(seqs, lengths, 500, cmd);
        break;
      }

      case 2: { // Interest
        float *seqs[6] = {sad0, sad1, sad2, sad3, sad4, sad5};
        int lengths[6]  = {5,1,5,5,1,5};
        startSequence(seqs, lengths, 500, cmd);
        break;
      }

      case 3: { // Surprise
        float *seqs[6] = {surprise0, surprise1, surprise2, surprise3, surprise4, surprise5};
        int lengths[6]  = {9,1,9,9,1,9};
        startSequence(seqs, lengths, 125, cmd);
        break;
      }

      case 4: { // Surprise
        float *seqs[6] = {angry0, angry1, angry2, angry3, angry4, angry5};
        int lengths[6]  = {5,1,5,5,1,5};
        startSequence(seqs, lengths, 500, cmd);
        break;
      }

      case 5: { // Neutral
        float neutral[6][1] = { {90},{90},{90},{90},{90},{90} };
        float *seqs[6] = {neutral[0], neutral[1], neutral[2], neutral[3], neutral[4], neutral[5]};
        int lengths[6]  = {1,1,1,1,1,1};
        startSequence(seqs, lengths, 500, cmd);
        break;
      }

      case 0:
      case 6:
      case 7:
        Serial.println("face_error");
        break;
    }
  }

  updateSequence(); // advance sequence if time passed
  updateServos();   // move servos smoothly
}
