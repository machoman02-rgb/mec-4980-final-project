#include <AccelStepper.h>
#include <ESP32Servo.h>

// ===== Limit switch =====
const int limitPin = 18;
bool lastState = HIGH;
unsigned long lastChange = 0;
const unsigned long debounceMs = 30;

// ===== Servo (controlled by receiver CH5) =====
Servo myServo;
const int receiverPin = 5;               // CH5 input
const int servoPin    = 9;
int servoPosition     = 0;
int lastServoPosition = -1;

volatile unsigned long riseTimeServo = 0;
volatile unsigned int  pulseServo    = 1000;

// ===== Stepper (controlled by receiver CH2) =====
const int rcPin   = 16;                  // CH2 input
const int stepPin = 10;
const int dirPin  = 6;

AccelStepper stepper(AccelStepper::DRIVER, stepPin, dirPin);

volatile unsigned long riseTimeStepper  = 0;
volatile unsigned int  pulseStepper     = 1500;
volatile unsigned long lastPulseStepper = 0;

// ===== Stepper settings =====
const int center   = 1500;
const int deadzone = 80;                 // us either side of center

const float minFreq = 200;               // steps/sec just outside the deadzone
const float maxFreq = 2500;              // steps/sec at full stick
const float accel   = 3000;              // steps/sec^2 (lower = gentler ramp)

const unsigned long signalTimeout = 100000;  // us: stop if CH2 signal is lost

float currentSpeed = 0;                  // signed steps/sec (actual)
unsigned long lastUpdateTime = 0;

// ===== Modes =====
enum Mode { HOMING, RC_CONTROL, BACKING_OFF };
Mode mode = HOMING;                      // start by homing before RC control

// ===== HOMING settings =====
const float homingSpeed    = 400;        // steps/sec driving in the negative direction
const long  homingMaxSteps = 30000;      // safety: give up if the switch isn't found by then
bool homingHighTiming = false;           // switch must stay HIGH for debounceMs to count
unsigned long homingHighSince = 0;

// ===== BACK-OFF settings =====
const long  backoffSteps = 200;          // steps to back away from the switch
const float backoffSpeed = 500;          // steps/sec during back-off
const int   defaultBackoffDir = -1;      // used only if the switch is hit while stopped

// ===== APPROACH SLOWDOWN settings (toward the switch) =====
const float creepSpeed    = 250;         // slowest approach speed (keep >= minFreq, never 0)
const float approachDecel = 2000;        // steps/sec^2 slowdown rate (keep below accel)

// ===== FAR-END DECELERATION settings (away from the switch) =====
const long  farSlowStart = 21000;        // count where the ramp-down begins
const float farRampSteps = 2000;         // steps over which it ramps to a stop
                                         // (stops at farSlowStart + farRampSteps)

bool homed = false;                      // true after the switch has been hit once
int  awayDir = defaultBackoffDir;        // direction pointing away from the switch

// ===== Step count print =====
const unsigned long printInterval = 100; // ms between prints
unsigned long lastPrint = 0;

// ===== Interrupts =====
void IRAM_ATTR readStepperPWM() {
  if (digitalRead(rcPin) == HIGH) {
    riseTimeStepper = micros();
  } else {
    pulseStepper = micros() - riseTimeStepper;
    lastPulseStepper = micros();
  }
}

void IRAM_ATTR readServoPWM() {
  if (digitalRead(receiverPin) == HIGH) {
    riseTimeServo = micros();
  } else {
    pulseServo = micros() - riseTimeServo;
  }
}

void setup() {
  Serial.begin(115200);

  // Limit switch
  pinMode(limitPin, INPUT_PULLDOWN);

  // Receiver inputs
  pinMode(rcPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(rcPin), readStepperPWM, CHANGE);

  pinMode(receiverPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(receiverPin), readServoPWM, CHANGE);

  // Servo
  myServo.setPeriodHertz(50);
  myServo.attach(servoPin, 500, 2400);
  myServo.write(0);

  // Stepper
  stepper.setMaxSpeed(maxFreq);
  stepper.setAcceleration(accel);        // used during the back-off move
  stepper.setMinPulseWidth(5);           // us, increase if your driver needs it
  stepper.setCurrentPosition(0);

  lastUpdateTime = micros();
}

void loop() {
  unsigned long now = micros();

  // ===== Read RC safely =====
  unsigned int stepPulse, srvPulse;
  unsigned long lastPulse;
  noInterrupts();
  stepPulse = pulseStepper;
  srvPulse  = pulseServo;
  lastPulse = lastPulseStepper;
  interrupts();

  // ===== Limit switch =====
  bool limitHit = false;
  bool switchState = digitalRead(limitPin);

  if (mode == HOMING) {
    // Level-based while homing, so a switch that is already pressed at power-up is caught
    if (switchState == HIGH) {
      if (!homingHighTiming) {
        homingHighTiming = true;
        homingHighSince = millis();
      }
      if (millis() - homingHighSince >= debounceMs) {
        limitHit = true;
      }
    } else {
      homingHighTiming = false;
    }
  }
  else if ((switchState != lastState) && (millis() - lastChange > debounceMs)) {
    lastChange = millis();

    if (switchState == HIGH) {
      limitHit = true;
    }
  }
  lastState = switchState;

  // ===== Limit hit: stop, zero count, start back-off (homing or normal) =====
  if (limitHit && (mode == RC_CONTROL || mode == HOMING)) {
    int backoffDir;
    if (mode == HOMING)        backoffDir = +1;   // homing drives negative, so back off positive
    else if (currentSpeed > 0) backoffDir = -1;   // was moving +, back off in -
    else if (currentSpeed < 0) backoffDir = +1;   // was moving -, back off in +
    else                       backoffDir = defaultBackoffDir;

    awayDir = backoffDir;                          // remember which side is "away"
    homed = true;                                  // position 0 is now the switch

    currentSpeed = 0;                              // stop immediately
    stepper.setCurrentPosition(0);                 // zero the step count at the switch

    stepper.setMaxSpeed(backoffSpeed);
    stepper.moveTo(backoffDir * backoffSteps);     // back off
    mode = BACKING_OFF;
  }

  // ===== Stepper =====
  if (mode == HOMING) {
    // ----- HOMING: drive negative until the limit switch triggers -----
    stepper.setSpeed(-homingSpeed);
    stepper.runSpeed();

    if (stepper.currentPosition() < -homingMaxSteps) {   // safety: switch never found
      Serial.println("Homing failed: limit switch not found");
      currentSpeed = 0;
      lastUpdateTime = micros();
      mode = RC_CONTROL;                                 // hand over (not homed)
    }
  }
  else if (mode == BACKING_OFF) {
    // ----- BACK-OFF: run the move away from the switch -----
    stepper.run();

    if (stepper.distanceToGo() == 0) {             // back-off finished
      stepper.setMaxSpeed(maxFreq);
      currentSpeed = 0;
      lastUpdateTime = micros();
      mode = RC_CONTROL;                           // FS-iA6 takes over from here
    }
  }
  else {
    // ----- CH2 -> target stepper speed (signed) -----
    float targetSpeed = 0;
    bool signalOK = (now - lastPulse) < signalTimeout;

    if (signalOK) {
      float input = (float)((int)stepPulse - center) / 500.0;
      float dz = deadzone / 500.0;

      if (fabs(input) >= dz) {
        float sign = (input > 0) ? 1.0 : -1.0;
        float mag = (fabs(input) - dz) / (1.0 - dz);
        mag = constrain(mag, 0.0, 1.0);

        float expo = mag * mag * mag;              // exponential throttle curve
        targetSpeed = sign * (minFreq + expo * (maxFreq - minFreq));
      }
    }

    // ----- APPROACH SLOWDOWN: slow toward the switch (never below creepSpeed) -----
    if (homed && targetSpeed != 0 && (targetSpeed * awayDir) < 0) {  // moving toward switch
      float distToSwitch = (float)(stepper.currentPosition() * awayDir);
      if (distToSwitch < 0) distToSwitch = 0;

      float approachLimit = creepSpeed + sqrt(2.0 * approachDecel * distToSwitch);

      if (fabs(targetSpeed) > approachLimit) {
        targetSpeed = (targetSpeed > 0) ? approachLimit : -approachLimit;
      }
    }

    // ----- FAR-END DECELERATION: ramp down past farSlowStart (moving away) -----
    if (homed && targetSpeed != 0 && (targetSpeed * awayDir) > 0) {  // moving away from switch
      float distFromSwitch = (float)(stepper.currentPosition() * awayDir);

      if (distFromSwitch > farSlowStart) {
        float past = distFromSwitch - farSlowStart;
        float farLimit = 0;

        if (past < farRampSteps) {
          farLimit = maxFreq * sqrt(1.0 - past / farRampSteps);   // constant-decel ramp
        }

        if (farLimit < minFreq) {
          targetSpeed = 0;                                        // end of ramp: stop
        } else if (fabs(targetSpeed) > farLimit) {
          targetSpeed = (targetSpeed > 0) ? farLimit : -farLimit;
        }
      }
    }

    // ----- Ramp actual speed toward target -----
    float dt = (now - lastUpdateTime) / 1000000.0;
    lastUpdateTime = now;

    float maxChange = accel * dt;
    float diff = targetSpeed - currentSpeed;

    if (diff > maxChange)       currentSpeed += maxChange;
    else if (diff < -maxChange) currentSpeed -= maxChange;
    else                        currentSpeed  = targetSpeed;

    // Below start speed: kick to minFreq if accelerating, otherwise stop
    if (fabs(currentSpeed) < minFreq) {
      if (targetSpeed > 0 && currentSpeed >= 0)      currentSpeed = minFreq;
      else if (targetSpeed < 0 && currentSpeed <= 0) currentSpeed = -minFreq;
      else                                           currentSpeed = 0;
    }

    stepper.setSpeed(currentSpeed);
    stepper.runSpeed();                            // call as often as possible
  }

  // ===== Servo control from CH5 =====
  if (srvPulse > 1500)      servoPosition = 90;
  else if (srvPulse > 900)  servoPosition = 0;

  if (servoPosition != lastServoPosition) {
    myServo.write(servoPosition);
    lastServoPosition = servoPosition;
  }

  // ===== Continuous step count print =====
  if (millis() - lastPrint >= printInterval) {
    lastPrint = millis();
    Serial.print("Steps: ");
    Serial.println(stepper.currentPosition());
  }
}