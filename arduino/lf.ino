// lf.ino Dec 23, 2026
// Notes: Change from +/-22.5 degree turn increments to +/-5.625
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Keypad.h>
#include <hd44780.h>                       // main hd44780 header
#include <hd44780ioClass/hd44780_I2Cexp.h> // i2c expander i/o class header

hd44780_I2Cexp lcd; // declare lcd object: auto locate & auto config expander chip

// LCD geometry
const int LCD_COLS = 16;
const int LCD_ROWS = 2;
//[LCD Connections]
//GND: gnd
//VCC: 5V
//SDA: pin 20 on ATmega2560
//SCL: pin 21 on ATmega2560

//Kinematics: The branch of mechanics and physics that describes the
//motion of objects and systeme without considering the forces or 
//masses that cause that motion.

bool GotKeypad = false;
char gFilename[7];
char da[4];
const char CMD_EXIT_MODE0 = '#';
const char EOF_CHAR = '^';

//SD reader - MEGA 2560 pinouts
#define CS 53
//SCK    D52
//MOSI   D51
//MISO   D50
//VCC    5V
//GND    GND

// Keypad definitions

const byte ROWS = 4; 
const byte COLS = 4; 

char Keypadkeys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

byte rowPins[ROWS] = {32, 33, 34, 35};
//pin mapping: 32->1, 33->2, 34->3, 35->4

byte colPins[COLS] = {36, 37, 38, 39};
//pin mapping: 36->5, 37->6, 38->7, 39->8

Keypad customKeypad = Keypad(makeKeymap(Keypadkeys), rowPins, colPins, ROWS, COLS); 

// HARDWARE & KINEMATICS CONSTANTS

//pulsesPerTurn (PPR): Calculated using the following 2 constants - 16.0f is used
//because we look at 1 of 4 pulses when encoder A (yellow) is rising. Also
//known as PPR (Pulses per revolution). 50 is also a given because we are
//using a 50:1 gearmotor. PPT/PPR = 800
//pulsesPerMeter (PPM) = PPR x rotations per meter 3.35065f. Rotations Per Meter
//Calculation: 1.)Convert wheel diameter D in millimeters (mm) to 
//meters 95mm/1000 = 0.095 meters. 2.) Calculate the wheel circumference
//to determine the distance the wheel/robot has traveled in 1 wheel rotation (DPR).
//C=Pi*D => C = 3.141592(0.095) = 0.2984593f => DPR 3.) Calculate rotationsPerMeter (RPM)
//using 0.2984593. 1.0m/0.2984513 = 3.35063f => RPM 4.) Calculate pulsesPerMeter
//PPM = PPR * RPM -> PPM = 800 * 3.35063 = 2680.504f 5.) metersPerPulse (MPP):
// MPP = 1 METER / PPM -> 1/2680.504 -> 0.00037306f

const float pulsesPerTurn  = 16.0f * 50.0f;            // 800.0 pulses/turn (1X decoding)
const float pulsesPerMeter = pulsesPerTurn * 4.89708f;  // 3917.664 pulses/m (65mm wheel)
const float metersPerPulse = 1.0f / pulsesPerMeter;    // 0.00025525f
const float TRACK_WIDTH    = 0.241f;                  // 
const float CRUISE_SPEED_MPS = 0.42f;

// Left Motor (Leader) - BTS7960 #1
const int ENC_L_A   = 2;   // Hardware Interrupt 0
const int ENC_L_B   = 18;  // Direction check pin
const int L_RPWM    = 11;  // Forward PWM
const int L_LPWM    = 10;  // Reverse PWM

// Right Motor (Follower) - BTS7960 #2
const int ENC_R_A   = 3;   // Hardware Interrupt 1
const int ENC_R_B   = 19;  // Direction check pin
const int R_RPWM    = 6;   // Forward PWM
const int R_LPWM    = 7;   // Reverse PWM

// STATE VARIABLES & PID TUNING

char currentMode = '0';  // '0' = Idle/Keypad Wait, 'A' = Remote, 'B' = Record, 'C; = Replay
float scrub = 1.00f;
//(8.5/8) == 1.0625; 8.6/8 = 1.075
//0.875*1.0625 == 
//float scrub_factor[2] = {1.0625f, 1.075f}; //scrub_factor[0] -> CW; scrub_factor[1] -> CCW;
//0.875*1.0625 == 0.9296875; 0.875*1.075 = 0.940625
float scrub_factor[2] = {0.9296875f, 0.940625f}; //scrub_factor[0] -> CW; scrub_factor[1] -> CCW;

volatile long encoderTicks[2] = {0, 0}; // [0] = Left, [1] = Right
long prevEncoderTicks[2]      = {0, 0};
float positionChange[2]       = {0.0f, 0.0f}; // Distance per loop (m)

// Starting ticks snapshot for straight-line tick sync
long moveStartTicksL = 0;
long moveStartTicksR = 0;

// Global Odometry Pose
float poseX     = 0.0f;
float poseY     = 0.0f;
float poseTheta = 0.0f;

// Target velocities (m/s and rad/s)
float targetLinearVel  = 0.0f;
float targetAngularVel = 0.0f;

// Leader PID (Left Wheel)
float Kp_L = 140.0f, Ki_L = 35.0f, Kd_L = 0.0f;
float integral_L = 0.0f, prevError_L = 0.0f;

// Follower PID (Right Wheel)
float Kp_R = 145.0f, Ki_R = 38.0f, Kd_R = 0.0f;
float integral_R = 0.0f, prevError_R = 0.0f;

// Feed-forward gain: ~280 PWM per 1.0 m/s (at 0.65 m/s, immediately supplies ~182 PWM)
const float Kff = 280.0f; 

// 2. Increase Kp_SYNC from 5.0f for immediate straight-line correction
const float Kp_SYNC      = 9.0f;

// Loop Timing (All in Microseconds)
unsigned long lastLoopMicros = 0;
const unsigned long LOOP_INTERVAL_US = 20000UL; // 20,000 us = 20 ms (50 Hz)
unsigned int printCounter = 0;

// For auto-stop behavior
char currentCmd = '3';
unsigned long lastCmdTimeMs = 0;
const unsigned long CMD_WATCHDOG_MS = 500; // Auto-stop if Nano signal drops for > 0.5s

// Waypoint variables

const int MAX_WAYPOINTS = 25;

enum ActionType : uint8_t {
  ACT_NONE  = 0,
  ACT_DRIVE = 1, // value = meters (+ forward, - reverse)
  ACT_TURN  = 2,  // value = degrees (+ CCW left, - CW right)
  ACT_PAUSE = 3
};

struct Waypoint {
  uint8_t action;
  float value;
  float speed;
};

struct TripRecord {
  uint8_t count;
  Waypoint steps[MAX_WAYPOINTS];
};

TripRecord currentTrip;
bool isRecording = false;
bool FinishedTrip = false;

// Pose snapshot when the current manual segment began
float segStartX     = 0.0f;
float segStartY     = 0.0f;
float segStartTheta = 0.0f;
char activeRecCmd   = '3'; // Tracks what we are currently recording ('1','2','4','5', or '3' idle)

// ENCODER INTERRUPT SERVICE ROUTINES
void isrLeftEncoder()  { digitalRead(ENC_L_B) == HIGH ? encoderTicks[0]++ : encoderTicks[0]--; }
void isrRightEncoder() { digitalRead(ENC_R_B) == HIGH ? encoderTicks[1]-- : encoderTicks[1]++; }

// BTS7960 MOTOR DRIVER HELPER

void setBTS7960Motor(int rpwmPin, int lpwmPin, float pwmVal)
{
  int pwm = constrain((int)abs(pwmVal), 0, 255);

  if (pwm == 0) {
    analogWrite(rpwmPin, 0);
    analogWrite(lpwmPin, 0);
  } else {
    if (pwmVal > 0) {
      analogWrite(rpwmPin, pwm);
      analogWrite(lpwmPin, 0);
    } else {
      analogWrite(rpwmPin, 0);
      analogWrite(lpwmPin, pwm);
    }
  }
}

// MAIN CONTROL & ODOMETRY LOOP

// --- Avoidance State Variables (Global) ---
int avoidanceStage = 0;          // 0=None, 1='D' RX, 2='A' Sent, 3=String RX, 4=Executing
char avoidCmdBuf[32];
int avoidCmdLen = 0;
int avoidCmdIdx = 0;
unsigned long avoidStageTimerMs = 0;
unsigned long avoidStepEndMs = 0;
bool avoidStepActive = false;

char piCmd = '3';
char oldPiCmd = '3';

void ResetWheelCounterVariables() {
  noInterrupts();
  encoderTicks[0] = 0;
  encoderTicks[1] = 0;  
  prevEncoderTicks[0] = 0;
  prevEncoderTicks[1] = 0;
  moveStartTicksL     = 0;
  moveStartTicksR     = 0;
  positionChange[0]   = 0.0f;
  positionChange[1]   = 0.0f;
  integral_L = 0.0f; prevError_L = 0.0f;
  integral_R = 0.0f; prevError_R = 0.0f;
  interrupts();
}
bool UDCforPi(float dt)
{
  if (dt <= 0.0f) return true;

  // Determine discrete Pi command state ('1'=Fwd, '2'=Rev, '3'=Stop, '4'=CCW Left, '5'=CW Right)
 
  if (fabs(targetLinearVel) < 0.001f && fabs(targetAngularVel) < 0.001f) {
    piCmd = '3';
  } else if (fabs(targetLinearVel) < 0.05f && fabs(targetAngularVel) >= 0.05f) {
    piCmd = (targetAngularVel >= 0.0f) ? '4' : '5'; // Stationary / pivot spin
  } else {
    piCmd = (targetLinearVel >= 0.0f) ? '1' : '2';  // Rolling forward or reverse
  }

  // Reset tick arrays & integrators ONLY after a stop ('3') or pivot spin ('4'/'5')
  if ((piCmd != oldPiCmd) && (piCmd == '1' || piCmd == '2')) {
    ResetWheelCounterVariables();
  }
  oldPiCmd = piCmd;

  // 1. Safely read encoder counts
  noInterrupts();
  long currentLeftTicks  = encoderTicks[0];
  long currentRightTicks = encoderTicks[1];
  interrupts();

  long deltaTicksL = currentLeftTicks - prevEncoderTicks[0];
  long deltaTicksR = currentRightTicks - prevEncoderTicks[1];
  prevEncoderTicks[0] = currentLeftTicks;
  prevEncoderTicks[1] = currentRightTicks;

  // 2. Calculate distance change (m) and actual wheel velocities (m/s)
  float distL = deltaTicksL * metersPerPulse;
  float distR = deltaTicksR * metersPerPulse;
  float actualVelL = distL / dt;
  float actualVelR = distR / dt;

  // 3. Update Odometry (Midpoint Runge-Kutta) & stream to Pi
  float dCenter = (distL + distR) / 2.0f;
  float rawDiff = distR - distL;
  float activeScrub = (rawDiff < 0.0f) ? scrub_factor[0] : scrub_factor[1];
  if (activeScrub <= 0.01f) activeScrub = 1.0f;

  float dTheta  = rawDiff / (TRACK_WIDTH * activeScrub);
  poseX     += dCenter * cos(poseTheta + (dTheta / 2.0f));
  poseY     += dCenter * sin(poseTheta + (dTheta / 2.0f));
  poseTheta += dTheta;

  float currentLinVel = dCenter / dt;
  float currentAngVel = dTheta / dt;
  //Serial3.print(F("O,"));
  //Serial3.print(poseX, 3);           Serial3.print(',');
  //Serial3.print(poseY, 3);           Serial3.print(',');
  //Serial3.print(poseTheta, 4);       Serial3.print(',');
  //Serial3.print(currentLinVel, 3);   Serial3.print(',');

  // 4. Calculate target wheel velocities & stop cleanly at zero
  float targetVelL = targetLinearVel - (targetAngularVel * TRACK_WIDTH / 2.0f);
  float targetVelR = targetLinearVel + (targetAngularVel * TRACK_WIDTH / 2.0f);

  if (fabs(targetVelL) < 0.001f && fabs(targetVelR) < 0.001f) {
    moveStartTicksL = currentLeftTicks;
    moveStartTicksR = currentRightTicks;
    integral_L = 0.0f; prevError_L = 0.0f;
    integral_R = 0.0f; prevError_R = 0.0f;
    setBTS7960Motor(L_RPWM, L_LPWM, 0);
    setBTS7960Motor(R_RPWM, R_LPWM, 0);
    return true;
  }

  // 5. Symmetric straight-line tick sync
  float syncTrim = 0.0f;
  if (fabs(targetLinearVel) >= 0.001f && fabs(targetAngularVel) < 0.08f) {
  //if (fabs(targetLinearVel) >= 0.001f && fabs(targetAngularVel) < 0.03f) {
    long tripTicksL = currentLeftTicks - moveStartTicksL;
    long tripTicksR = currentRightTicks - moveStartTicksR;
    float syncErrorMeters = (tripTicksL - tripTicksR) * metersPerPulse;
    syncTrim = 0.5f * Kp_SYNC * syncErrorMeters;
    //syncTrim = 0.5f * 18.0f * syncErrorMeters;
  } else {
    moveStartTicksL = currentLeftTicks;
    moveStartTicksR = currentRightTicks;
  }

  float cmdVelL = targetVelL - syncTrim;
  float cmdVelR = targetVelR + syncTrim;

  // 6. Independent Left & Right PID + Feed-Forward (Proportional 26.0f / 32.0f slowdown floors)
  float error_L      = cmdVelL - actualVelL;
  integral_L         = constrain(integral_L + (error_L * dt), -5.0f, 5.0f);
  float derivative_L = (error_L - prevError_L) / dt;
  float outputPWM_L  = (cmdVelL * Kff) + (Kp_L * error_L) + (Ki_L * integral_L) + (Kd_L * derivative_L);
  prevError_L        = error_L;

  if (cmdVelL > 0.0f && outputPWM_L < 0.0f) outputPWM_L = 0.0f;
  if (cmdVelL < 0.0f && outputPWM_L > 0.0f) outputPWM_L = 0.0f;
  if (cmdVelL > 0.03f && outputPWM_L < 26.0f) outputPWM_L = 26.0f;
  if (cmdVelL < -0.03f && outputPWM_L > -26.0f) outputPWM_L = -26.0f;

  float error_R      = cmdVelR - actualVelR;
  integral_R         = constrain(integral_R + (error_R * dt), -5.0f, 5.0f);
  float derivative_R = (error_R - prevError_R) / dt;
  float outputPWM_R  = (cmdVelR * 340.0f) + (Kp_R * error_R) + (Ki_R * integral_R) + (Kd_R * derivative_R);
  prevError_R        = error_R;

  if (cmdVelR > 0.0f && outputPWM_R < 0.0f) outputPWM_R = 0.0f;
  if (cmdVelR < 0.0f && outputPWM_R > 0.0f) outputPWM_R = 0.0f;
  if (cmdVelR > 0.03f && outputPWM_R < 32.0f) outputPWM_R = 32.0f;
  if (cmdVelR < -0.03f && outputPWM_R > -32.0f) outputPWM_R = -32.0f;

  // 7. Apply PWM to BTS7960 Drivers
  setBTS7960Motor(L_RPWM, L_LPWM, outputPWM_L);
  setBTS7960Motor(R_RPWM, R_LPWM, outputPWM_R);

  //static unsigned long lastLcdMs = 0;
  //if (millis() - lastLcdMs >= 250UL) {
  //  lastLcdMs = millis();
  //  lcd.setCursor(0, 1);
  //  lcd.print(F("dT:"));
  //  lcd.print(currentLeftTicks - currentRightTicks);
  //  lcd.print(F("    "));
  //}
  return true;  
}

void updateDriveControl(float dt)
{
  if (dt <= 0.0f) return;

  // 1. Safely read encoder counts
  noInterrupts();
  long currentLeftTicks  = encoderTicks[0];
  long currentRightTicks = encoderTicks[1];
  interrupts();

  long deltaTicksL = currentLeftTicks - prevEncoderTicks[0];
  long deltaTicksR = currentRightTicks - prevEncoderTicks[1];
  prevEncoderTicks[0] = currentLeftTicks;
  prevEncoderTicks[1] = currentRightTicks;

  // 2. Calculate distance change in meters
  positionChange[0] = deltaTicksL * metersPerPulse;
  positionChange[1] = deltaTicksR * metersPerPulse;

  // 3. Calculate actual wheel velocities (m/s)
  float actualVelL = positionChange[0] / dt;
  float actualVelR = positionChange[1] / dt;

  // 4. Calculate target wheel velocities
  float targetVelL = targetLinearVel - (targetAngularVel * TRACK_WIDTH / 2.0f);
  float targetVelR = targetLinearVel + (targetAngularVel * TRACK_WIDTH / 2.0f);

  // Stop immediately and reset integrals if target is zero
  if (abs(targetVelL) < 0.001f && abs(targetVelR) < 0.001f) {
    integral_L = 0.0f; prevError_L = 0.0f;
    integral_R = 0.0f; prevError_R = 0.0f;
    setBTS7960Motor(L_RPWM, L_LPWM, 0);
    setBTS7960Motor(R_RPWM, R_LPWM, 0);
    return;
  }

  // LEADER PID (Left Wheel tracks targetVelL)
  float error_L      = targetVelL - actualVelL;
  integral_L         = constrain(integral_L + (error_L * dt), -3.0f, 3.0f);
  float derivative_L = (error_L - prevError_L) / dt;
  
  // LEADER PID + Feed-Forward
  float outputPWM_L = (targetVelL * Kff) + (Kp_L * error_L) + (Ki_L * integral_L) + (Kd_L * derivative_L);
  prevError_L        = error_L;

  if (targetVelL > 0 && outputPWM_L < 0) outputPWM_L = 0;
  if (targetVelL < 0 && outputPWM_L > 0) outputPWM_L = 0;

  // FOLLOWER PID (Decoupled for pivot turns; Position + Velocity sync for straight travel)
  float followerTargetVel;
  if (abs(targetLinearVel) < 0.001f) {
    // Pivot turn: Right wheel tracks its own independent target velocity
    followerTargetVel = targetVelR;
  } else if (abs(targetAngularVel) < 0.001f) {
    // Straight travel: Match Left velocity + catch up on any cumulative tick lag
    long tripTicksL = currentLeftTicks - moveStartTicksL;
    long tripTicksR = currentRightTicks - moveStartTicksR;
    float syncErrorMeters = (tripTicksL - tripTicksR) * metersPerPulse;
    followerTargetVel = actualVelL + (Kp_SYNC * syncErrorMeters);
  } else {
    // Arcing turn: Velocity offset tracking
    float turnSpeedDiff = targetVelR - targetVelL;
    followerTargetVel = actualVelL + turnSpeedDiff;
  }

  float error_R      = followerTargetVel - actualVelR;
  integral_R         = constrain(integral_R + (error_R * dt), -3.0f, 3.0f);
  float derivative_R = (error_R - prevError_R) / dt;
  
  // FOLLOWER PID + Feed-Forward
  float outputPWM_R = (followerTargetVel * Kff) + (Kp_R * error_R) + (Ki_R * integral_R) + (Kd_R * derivative_R);
  prevError_R        = error_R;

  if (followerTargetVel > 0 && outputPWM_R < 0) outputPWM_R = 0;
  if (followerTargetVel < 0 && outputPWM_R > 0) outputPWM_R = 0;

  // 7. Apply PWM to BTS7960 Drivers
  setBTS7960Motor(L_RPWM, L_LPWM, outputPWM_L);
  setBTS7960Motor(R_RPWM, R_LPWM, outputPWM_R);

  // 8. Update Odometry (Midpoint Runge-Kutta)
  float dCenter = (positionChange[0] + positionChange[1]) / 2.0f;  
  float dTheta  = (positionChange[1] - positionChange[0]) / (TRACK_WIDTH * scrub); 

  poseX     += dCenter * cos(poseTheta + (dTheta / 2.0f));
  poseY     += dCenter * sin(poseTheta + (dTheta / 2.0f));
  poseTheta += dTheta;
}

// ONBOARD AUTONOMOUS MOTION HELPERS

void stopMotorsCleanly() {
  targetLinearVel  = 0.0f;
  targetAngularVel = 0.0f;
  updateDriveControl(LOOP_INTERVAL_US / 1000000.0f);
}

void runControlLoopFor(unsigned long durationMs) {
  unsigned long startMicros    = micros();
  unsigned long durationMicros = durationMs * 1000UL;

  while (micros() - startMicros < durationMicros) {
    unsigned long now = micros();
    if (now - lastLoopMicros >= LOOP_INTERVAL_US) {
      float dt = (now - lastLoopMicros) / 1000000.0f;
      lastLoopMicros = now;
      updateDriveControl(dt);
    }
  }
}

// Non-blocking emergency Mode 0 exit check for autonomous trips (Case 'C')
bool checkNanoForExit() {
  char nanoCmd = checkSerial(Serial2);
  if (nanoCmd == CMD_EXIT_MODE0) {
    Serial.println(F("EMERGENCY ABORT: Mode 0 Exit received from Nano!"));
    resetAvoidance();
    resetToModeZero();
    return true;
  }
  return false;
}


void driveDistance(float distanceMeters, float speedMps, bool allowDetour = true) {
  if (distanceMeters == 0.0f || speedMps == 0.0f) {
    stopMotorsCleanly();
    return;
  }

  noInterrupts();
  moveStartTicksL = encoderTicks[0];
  moveStartTicksR = encoderTicks[1];
  interrupts();

  // 1. Snapshot starting pose and pre-compute trig for fast 50 Hz projected-distance math
  float startX     = poseX;
  float startY     = poseY;
  float startTheta = poseTheta;
  float cosStart   = cos(startTheta);
  float sinStart   = sin(startTheta);

  float direction  = (distanceMeters > 0.0f) ? 1.0f : -1.0f;
  float targetDist = abs(distanceMeters);
  float maxSpeed   = abs(speedMps);

  // Extra timeout margin so a mid-leg LiDAR detour doesn't trip the safety ceiling
  unsigned long maxDurationUs = (unsigned long)(((targetDist / maxSpeed) * 3.5f + 6.0f) * 1000000.0f);
  unsigned long moveStartUs   = micros();
  const float rampDurationSec = 0.20f;

  // First change -> resetAvoidance(); commented out
  targetAngularVel = 0.0f;

  while (true) {
    // 2. Wireless Nano remote (Serial2) Mode 0 emergency abort ALWAYS takes priority
    if (checkNanoForExit()) {
      resetAvoidance();
      return;
    }

    // 3. Only check Pi LiDAR (Serial3) when driving forward (direction > 0)
    if (allowDetour && direction > 0.0f) {
      if (avoidanceStage == 0) {
        char piCmd = checkSerial(Serial3);
        if (piCmd == 'D') {
          Serial.println(F("Trip Leg: RX 'D' from Pi -> Starting 4-stage detour"));
          avoidanceStage = 1;
        }
      }

      // If a detour is active (Stages 1..4), let processPiAvoidance() control the motors
      if (avoidanceStage != 0) {
        processPiAvoidance();

        // Keep 50 Hz PID & Odometry loop running so poseX/poseY track the detour!
        unsigned long now = micros();
        if (now - lastLoopMicros >= LOOP_INTERVAL_US) {
          float dt = (now - lastLoopMicros) / 1000000.0f;
          lastLoopMicros = now;
          updateDriveControl(dt);
        }

        // The instant Stage 4 finishes (avoidanceStage resets to 0), reset soft-start ramp
        if (avoidanceStage == 0) {
          Serial.println(F("Trip Leg: Detour complete -> Resuming remaining distance"));
          noInterrupts();
          moveStartTicksL = encoderTicks[0];
          moveStartTicksR = encoderTicks[1];
          interrupts();
          moveStartUs = micros();
          targetAngularVel = 0.0f;
        }
        continue; // Skip normal straight-line velocity drive until detour finishes
      }
    }

    // 4. Normal Straight-Line Cruise & Projected-Distance Check
    unsigned long elapsedUs = micros() - moveStartUs;
    if (elapsedUs > maxDurationUs) {
      Serial.println(F("SAFETY TIMEOUT: driveDistance aborted!"));
      break;
    }

    unsigned long now = micros();
    if (now - lastLoopMicros >= LOOP_INTERVAL_US) {
      float dt = (now - lastLoopMicros) / 1000000.0f;
      lastLoopMicros = now;

      float elapsedSec = elapsedUs / 1000000.0f;
      float rampFactor = constrain(elapsedSec / rampDurationSec, 0.40f, 1.0f);
      targetLinearVel  = (maxSpeed * rampFactor) * direction;

      updateDriveControl(dt);

      // Project current (poseX, poseY) onto original heading (startTheta)
      // Automatically accounts for forward progress made during any LiDAR detour!
      float dx = poseX - startX;
      float dy = poseY - startY;
      float forwardProgress = ((dx * cosStart) + (dy * sinStart)) * direction;

      if (forwardProgress >= targetDist) {
        break;
      }
    }
  }
 
  stopMotorsCleanly();
  if (avoidanceStage == 0) resetAvoidance();  // <- Second Change
}

void turnAngle(float angleDegrees, float angularSpeedRadSec) {
  if (angleDegrees == 0.0f || angularSpeedRadSec == 0.0f) {
    stopMotorsCleanly();
    return;
  }

  scrub = angleDegrees > 0 ? scrub_factor[0] : scrub_factor[1];

  float startTheta = poseTheta;
  float targetRad  = radians(abs(angleDegrees));
  float direction  = (angleDegrees >= 0.0f) ? 1.0f : -1.0f;

  unsigned long maxDurationUs = (unsigned long)(((targetRad / abs(angularSpeedRadSec)) * 2.5f + 2.0f) * 1000000.0f);
  unsigned long moveStartUs   = micros();

  targetLinearVel  = 0.0f;
  targetAngularVel = abs(angularSpeedRadSec) * direction;

  while (true) {
    if (micros() - moveStartUs > maxDurationUs) {
      Serial.println("SAFETY TIMEOUT: turnAngle aborted!");
      break;
    }

    unsigned long now = micros();
    if (now - lastLoopMicros >= LOOP_INTERVAL_US) {
      float dt = (now - lastLoopMicros) / 1000000.0f;
      lastLoopMicros = now;
      updateDriveControl(dt);

      float remainingRad = targetRad - abs(poseTheta - startTheta);
      if (remainingRad <= 0.0f) {
        break;
      }

      // Taper angular speed during the last 15 degrees (0.262 rad) to prevent coasting overshoot
      float currentTurnSpeed = abs(angularSpeedRadSec);
      if (remainingRad < 0.262f) {
        currentTurnSpeed = max(1.05f, currentTurnSpeed * (remainingRad / 0.262f));
      }
      targetAngularVel = currentTurnSpeed * direction;
    }
  }

  // eat extra turn chars.
  while (Serial2.available() > 0) Serial2.read();
  stopMotorsCleanly();
}

void flushbuf(char buf[], int bufsize) { for (int k=0; k<bufsize; k++) buf[k] = '\0'; }

void clearLCD() {
  lcd.setCursor(0,0);   //col, row
  lcd.clear();
  lcd.setCursor(0,1);
  lcd.clear();
  lcd.setCursor(0,0);
}

bool DeleteTrip(char a, char b) {

  clearLCD();
  if (!SD.begin(CS)) {    
    lcd.print(F("SD Failure"));
    delay(50000);
    return false;
  }

  lcd.print(F("SD Initialized"));

  gFilename[0]=a;
  gFilename[1]=b;
  gFilename[2]='.';
  gFilename[3]='b';  
  gFilename[4]='i';
  gFilename[5]='n';
  gFilename[6]='\0';

  if (SD.exists(gFilename))
  {
    SD.remove(gFilename);
    clearLCD();
    lcd.print(gFilename);    
    lcd.print(F(" Is Deleted."));
    return true;
  }
  else
  {
    clearLCD();
    lcd.print(gFilename);
    lcd.print(F(" not found."));
    flushbuf(gFilename,7); 
    return false;
  }
}

//// comms

// Unified non-blocking single-char serial reader
char checkSerial(HardwareSerial& port) {
  if (port.available() > 0) {
    return (char)port.read();
  }
  return '\0';
}

void resetAvoidance() {
  avoidanceStage = 0;
  avoidCmdLen = 0;
  avoidCmdIdx = 0;
  avoidStepActive = false;
}

// Non-blocking 4-stage Pi obstacle avoidance handler
void processPiAvoidance() {
  switch (avoidanceStage) {
    case 1: // Stage 1: 'D' received -> Stop motors, flush Serial3, send 'A' ack
      stopMotorsCleanly();
      while (Serial3.available() > 0) Serial3.read(); // Clear any duplicate 'D's
      avoidCmdLen = 0;
      Serial3.write('A');
      Serial.println(F("Stage 1->2: Sent 'A' ack to Pi"));
      avoidStageTimerMs = millis();
      avoidanceStage = 2;
      break;

    case 2: // Stage 2: Wait for command string terminated by '\n' (max 1500ms timeout)
      while (Serial3.available() > 0) {
        char c = (char)Serial3.read();
        if (c == '\n' || c == '\r') {
          if (avoidCmdLen > 0) {
            avoidCmdBuf[avoidCmdLen] = '\0';
            avoidCmdIdx = 0;
            avoidStepActive = false;
            Serial.print(F("Stage 3: RX cmd string -> "));
            Serial.println(avoidCmdBuf);
            avoidanceStage = 3;
            return;
          }
        } else if (avoidCmdLen < (int)sizeof(avoidCmdBuf) - 1) {
          avoidCmdBuf[avoidCmdLen++] = c;
        }
      }
      if (millis() - avoidStageTimerMs > 1500UL) {
        Serial.println(F("Stage 2 TIMEOUT: No string from Pi -> Resetting"));
        resetAvoidance();
      }
      break;

    case 3: // Stage 3 -> 4: Transition to execution
      Serial.println(F("Stage 4: Executing sequence..."));
      avoidanceStage = 4;
      break;

    case 4: // Stage 4: Step through avoidCmdBuf[]
      if (!avoidStepActive) {
        if (avoidCmdIdx >= avoidCmdLen) {
          stopMotorsCleanly();
          Serial.println(F("Stage 4 COMPLETE -> Resetting to Stage 0"));
          resetAvoidance();
          return;
        }
        char stepCmd = avoidCmdBuf[avoidCmdIdx++];
        Serial.print(F("  Exec step ["));
        Serial.print(avoidCmdIdx);
        Serial.print(F("/"));
        Serial.print(avoidCmdLen);
        Serial.print(F("]: "));
        Serial.println(stepCmd);

        const float AVOID_BACKUP_M = -0.30f; // '2': Back up 30 cm
        const float AVOID_LEG_M    =  0.81f; // '1': 81 cm object bypass leg
        const float WALL_NUDGE_M   =  0.10f; // 'w': 10 cm diagonal wall-nudge step (~4 cm lateral shift)

        if (stepCmd == '2') {
          driveDistance(AVOID_BACKUP_M, 0.25f, false);
          avoidStepEndMs = millis() + 100UL;
        } else if (stepCmd == '1') {
          driveDistance(AVOID_LEG_M, 0.25f, false);
          avoidStepEndMs = millis() + 100UL;
        } else if (stepCmd == 'w') {
          driveDistance(WALL_NUDGE_M, 0.25f, false);
          avoidStepEndMs = millis() + 100UL;
        } else {
          handleCommand(stepCmd); // '4' (Right 22.5°), '5' (Left 22.5°), or '3' (Stop)
          avoidStepEndMs = millis() + 150UL;
        }
        avoidStepActive = true;
      } else if (millis() >= avoidStepEndMs) {
        avoidStepActive = false;
      }
      break;
  }
}

///// comms

void startNewTripRecording() {
  currentTrip.count = 0;
  activeRecCmd      = '3';
  segStartX         = poseX;
  segStartY         = poseY;
  segStartTheta     = poseTheta;
  isRecording       = true;
  Serial.println(F("REC: Started"));  
}

bool loadTripCSV(char *filename)
{
  currentTrip.count = 0;
  uint8_t lineBufidx = 0;
  uint8_t currentTripidx = 0;
  
  char ActionBuf[2];
  char ValueBuf[7];
  char SpeedBuf[5];
  char lineBuf[32];

  flushbuf(ActionBuf,2);
  flushbuf(ValueBuf,7);
  flushbuf(SpeedBuf,5);
  flushbuf(lineBuf,32);

  // SD required ops
  if (!SD.begin(CS))
  {
    clearLCD();    
    lcd.print(F("SD CARD"));
    lcd.setCursor(0,1);    
    lcd.print(F("Failure"));
    delay(10000);
    return false;
  }
  else
  {
    clearLCD();
    lcd.print(F("SD CARD Initialized"));
    delay(50000);
  }

  File file = SD.open(filename, FILE_READ);
  if (!file)
  {  
    clearLCD();
    lcd.print(F("File Not found:"));
    lcd.print(filename);
    delay(5000);
    return false;
  }


  //while (file.available() && currentTrip.count < MAX_WAYPOINTS)
  while (file.available())
  {
    char c = file.read();
    if (c == '^')
    {
      clearLCD();
      lcd.print(F("Found EOF ^"));
      delay(5000);
      break;
    }
    else if (c == '\n')       
    {
      if (lineBufidx > 0)           
      {
        lineBuf[lineBufidx] = '\0'; // Null-terminate line

        //dbg
        //clearLCD();
        //for (int i=0; i < lineBufidx; i++)        
        //{
        //  lcd.setCursor(i,0);
        //  Serial.print(lineBuf[i]);
        //}
        //delay(5000);

        char *tokAction = strtok(lineBuf, ",");
        char *tokValue  = strtok(NULL, ",");
        char *tokSpeed  = strtok(NULL, ",");

        if (tokAction != NULL && tokValue != NULL && tokSpeed != NULL)
        {
    
          // Copy token1 into part1 safely
          strncpy(ActionBuf, tokAction, sizeof(ActionBuf) - 1);
          ActionBuf[sizeof(ActionBuf) - 1] = '\0'; // Guarantee null-termination

          // Copy token2 into part2 safely
          strncpy(ValueBuf, tokValue, sizeof(ValueBuf) - 1);
          ValueBuf[sizeof(ValueBuf) - 1] = '\0';

          // Copy token3 into part3 safely
          strncpy(SpeedBuf, tokSpeed, sizeof(SpeedBuf) - 1);
          SpeedBuf[sizeof(SpeedBuf) - 1] = '\0';

          // Verify the stored arrays
          //dbg
          //Serial.println(ActionBuf); // Prints: CMD_MOVE
          //Serial.println(ValueBuf); // Prints: LEFT
          //Serial.println(SpeedBuf); // Prints: 250
        }
        currentTripidx = currentTrip.count;

        // 3. Convert text to numbers and assign to the nested struct
        currentTrip.steps[currentTripidx].action = (uint8_t)atoi(ActionBuf); // Converts string to integer
        currentTrip.steps[currentTripidx].value  = atof(ValueBuf);          // Converts string to float
        currentTrip.steps[currentTripidx].speed  = atof(SpeedBuf);          // Converts string to float    
  
        currentTrip.count++;
        flushbuf(ActionBuf,2);
        flushbuf(ValueBuf,7);
        flushbuf(SpeedBuf,5);
        flushbuf(lineBuf,14);          
      } 
      lineBufidx = 0;
    }
    else if (lineBufidx < sizeof(lineBuf) - 1)
    {
      lineBuf[lineBufidx++] = c;
    }
  }
  
  file.close();
  clearLCD();
  lcd.print(F("Loaded WPs: "));
  lcd.print(currentTrip.count);
  delay(5000);  
  return (currentTrip.count > 0);
}

bool GetKeypad() {
  
  char c;
  int k, j = 0;
  bool r = false;
  bool displayedMsg=false;  

  // eat leftover '#' -> stop/reset mode chars
  while (true)
  {
    if (Serial2.available() > 0)
    {
      c = Serial2.read();
    }
    if (c != CMD_EXIT_MODE0) break;
  }

  flushbuf(da, 4);
  flushbuf(gFilename, 7);

  again:  
  
  clearLCD();
  lcd.print(F("Enter mode: ")); 
    
  while (true)
  {    
    displayedMsg = false;      
    char c = customKeypad.getKey();
    if (c)
    {
      clearLCD();
      lcd.print(c);      
      if (c=='*')
      {    
        da[0]="";
        da[1]="";
        da[2]="";
        da[3]="";                          
        j=0;
        clearLCD();
        goto again;
      }                        
      else if (c=='#')
      {
        clearLCD();
        if (da[0]!='A')
        {
          lcd.print(F("Trip Name: "));
          lcd.setCursor(0,1);
          lcd.clear();
          lcd.print(da[1]);
          lcd.print(da[2]);
          lcd.print(F(".bin"));          
        }
        break;
      }
      else
      {
        clearLCD();
        da[j] = c;
        lcd.print(c);
        j++;
      }
    }
  }

  if (displayedMsg == false)
  {
    displayedMsg = true;      
    switch (da[0])
    {
    case 'A':
    {
      clearLCD();
      lcd.print(F("Remote Control"));      
      currentMode = 'A';
      r = true;
      break;
    }
    case 'B':
    {
      clearLCD();
      lcd.print(F("Record Trip: "));
      lcd.print(da[1]);
      lcd.print(da[2]);
      gFilename[0]=da[1];
      gFilename[1]=da[2];
      gFilename[2]='.';
      gFilename[3]='b';  
      gFilename[4]='i';
      gFilename[5]='n';
      gFilename[6]='\0';      
      startNewTripRecording();
      if (isRecording == true)
      {  
        r = isRecording;
        clearLCD();
        lcd.print(F("Recording: "));
        lcd.print(da[1]);
        lcd.print(da[2]);
        currentMode = 'B';
      }
      else
      {
        clearLCD();
        lcd.print(F("Record ERROR: "));
        delay(5000);
        lcd.print(da[1]);
        lcd.print(da[2]);
        goto again;
      }      
      break;      
    }
    case 'C':
    {     
      gFilename[0] = da[1];   
      gFilename[1] = da[2];   
      gFilename[2] = '.';
      gFilename[3] = 'b';
      gFilename[4] = 'i';
      gFilename[5] = 'n';
      gFilename[6] = '\0';
      
      currentMode = 'C';
      r = true;
      break;      
    }
    case 'D':
    {
      if (da[1] == '0' && da[2] == '0') {
        clearLCD();
        lcd.print(F("SLAM / Nav2 Mode"));
        currentMode = 'N';
        r = true;
        break;
      }
      clearLCD();
      lcd.print(F("Delete Trip: "));
      lcd.print(da[1]);
      lcd.print(da[2]);
      delay(3000);
      r = DeleteTrip(da[1],da[2]);
      r=true;
      if (r == true)
      {  
        clearLCD();        
        lcd.print(F("Deleted: "));        
        lcd.print(da[1]);
        lcd.print(da[2]);
        delay(5000);
        goto again;
      }
      else
      {
        clearLCD();
        lcd.print(F("Delete ERROR: "));
        lcd.print(da[1]);
        lcd.print(da[2]);
      }      
      break;      
    }
    default:
    {
      clearLCD();
      lcd.print(F("Invalid Entry"));      
      da[0]="";
      da[1]="";
      da[2]="";
      da[3]="";                          
      j=0;
      delay(5000);
      displayedMsg = false;
      goto again;
      break;
    }
  }
 }
     
 return r;
}

//
// SD file saving and retreiving
// ==========================================
// CSV SAVE & LOAD (Zero-Heap C-Strings)
// ==========================================
bool saveTripCSV(char *filename) {

  if (!SD.begin(CS))
  {
    clearLCD();
    lcd.print(F("SD CARD Failure"));
    delay(10000);
    return false;
  }
  else
  {
    
    clearLCD();
    lcd.print(F("SD CARD"));
    lcd.setCursor(0,1);
    lcd.print(F("Initialized"));
    delay(1000);
    clearLCD();
    lcd.print(F("Saving trip..."));
    delay(1000);
  }    
    
//  if (SD.exists(filename)) {
//    SD.remove(filename);
//  }

  File file = SD.open(filename, FILE_WRITE);
  if (!file) {
    clearLCD();
    lcd.print(F("SD Write Error"));
    return false;
  }

  for (uint8_t i = 0; i < currentTrip.count; i++) {
    file.print(currentTrip.steps[i].action);
    file.print(',');
    file.print(currentTrip.steps[i].value, 3); // 3 decimal places (1mm / 0.001 deg precision)
    file.print(',');
    file.println(currentTrip.steps[i].speed, 2);
  }

  file.print('^');
  file.close();
  clearLCD();
  lcd.print(F("Saved CSV: "));
  lcd.setCursor(0,1);
  lcd.print(filename);
  return true;
}

void replayCurrentTrip() {
  //dbg
  //Serial.print(F("Replaying trip. Steps: "));
  //Serial.println(currentTrip.count);

  lastLoopMicros = micros();

  for (uint8_t i = 0; i < currentTrip.count; i++) {
    // Abort immediately if the user pressed the Mode 0 exit button on the remote
    if (currentMode == 0) {
      Serial.println(F("Replay aborted by user."));
      return;
    }

    Waypoint step = currentTrip.steps[i];

    //dbg
    //Serial.print(F("Step "));
    //Serial.print(i + 1);
    //Serial.print(F("/"));
    //Serial.println(currentTrip.count);

    switch (step.action) {
      case ACT_DRIVE: // 1
      {
        driveDistance(step.value, step.speed);
        runControlLoopFor(250); // Brief 250ms settle pause before the next move
        break;
      }
      case ACT_TURN:  // 2
      {
        turnAngle(step.value, step.speed);
        runControlLoopFor(250); // Brief 250ms settle pause before the next move
        break;
      }
      case ACT_PAUSE: // 3
      {
        runControlLoopFor((unsigned long)(step.value * 1000.0f));
        break;
      }
      default:
      {
        //dbg
        //Serial.println(F("Unknown action type skipped."));
        break;
      }
    }
  }

  clearLCD();
  lcd.print(F("Trip replayed"));
  delay(5000);
  resetToModeZero(); // Cleanly stop motors, zero pose, and return to Keypad Mode 0
}

// ==========================================
// ROS 2 / NAV2 SERIAL3 BRIDGE ("V,lin,ang\n")
// ==========================================
char piRxBuf[48];
uint8_t piRxIdx = 0;
unsigned long lastNavVelMs = 0;
const unsigned long NAV_VEL_WATCHDOG_MS = 500UL;
bool frontBlocked = false;

void pollPiNavSerial() {
  while (Serial3.available() > 0) {
    char c = (char)Serial3.read();

    if (c == '\n' || c == '\r') {
      if (piRxIdx > 0) {
        piRxBuf[piRxIdx] = '\0';
        if (piRxBuf[0] == 'V' && piRxBuf[1] == ',') {
          char* comma2 = strchr(piRxBuf + 2, ',');
          if (comma2 != nullptr) {
            *comma2 = '\0';
            float reqLin = atof(piRxBuf + 2);
            float reqAng = atof(comma2 + 1);

            if (frontBlocked && reqLin > 0.0f) {
              targetLinearVel  = 0.0f;
              targetAngularVel = 0.0f;
            } else {
              targetLinearVel  = constrain(reqLin, -0.50f, 0.50f);
              targetAngularVel = constrain(reqAng, -2.00f, 2.00f);
            }
            lastNavVelMs = millis();
          }
        }
        piRxIdx = 0;
      }
    } else if (c == 'D' && piRxIdx == 0) {
      if (!frontBlocked) {
        frontBlocked = true;
        stopMotorsCleanly();
      }
    } else if (c == 'C' && piRxIdx == 0) {
      if (frontBlocked) {
        frontBlocked = false;
      }
    } else if (piRxIdx < sizeof(piRxBuf) - 1) {
      piRxBuf[piRxIdx++] = c;
    }
  }
}

// ==========================================
// 7. SETUP & MAIN LOOP
// ==========================================
void setup() {

  Serial.begin(115200);
  Serial2.begin(9600);
  Serial3.begin(9600);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  pinMode(L_RPWM, OUTPUT);
  pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT);
  pinMode(R_LPWM, OUTPUT);
  
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRightEncoder, RISING);
  delay(2000);

  //Note: [Block A] below must be commented out for debugging
  //and when the keypad is not connected or problems.
  //
  // [Block A] ->
  int status;
  status = lcd.begin(LCD_COLS, LCD_ROWS);
  if(status) // non zero status means it was unsuccesful
  {
    // hd44780 has a fatalError() routine that blinks an led if possible
    // begin() failed so blink error code using the onboard LED if possible
    hd44780::fatalError(status); // does not return
  }
  // initalization was successful, the backlight should be on now
  clearLCD();
  // <- [Block A]
  
  lastLoopMicros = micros();
}

void handleCommand(char cmd) {
  if (cmd == currentCmd) {
    lastCmdTimeMs = millis();
    return;
  }

  currentCmd = cmd;
  lastCmdTimeMs = millis();

  switch (cmd) {
    case '1': // FORWARD
      noInterrupts();
      moveStartTicksL = encoderTicks[0];
      moveStartTicksR = encoderTicks[1];
      interrupts();
      targetLinearVel  = CRUISE_SPEED_MPS;
      targetAngularVel = 0.0f;
      break;

    case '2': // REVERSE
      noInterrupts();
      moveStartTicksL = encoderTicks[0];
      moveStartTicksR = encoderTicks[1];
      interrupts();
      targetLinearVel  = -CRUISE_SPEED_MPS;
      targetAngularVel = 0.0f;
      break;

    case '4': // PIVOT LEFT (CCW)
      turnAngle(5.625f, 1.85f);
      currentCmd = '3'; // Reset state to stopped once 22.5 deg turn finishes
      break;
      
    case '5': // PIVOT RIGHT (CW)
      turnAngle(-5.625f, 1.85f);
      currentCmd = '3'; // Reset state to stopped once 22.5 deg turn finishes
      break;

    case '3': // STOP
    default:
      targetLinearVel  = 0.0f;
      targetAngularVel = 0.0f;
      break;
  }
}

void finalizeCurrentSegment() {
  if (!isRecording || activeRecCmd == '3') return;
  if (currentTrip.count >= MAX_WAYPOINTS) {
    Serial.println(F("REC: Max waypoints reached!"));
    isRecording = false;
    return;
  }

  Waypoint wp;
  wp.action = ACT_NONE;
  wp.value  = 0.0f;
  wp.speed  = 0.0f;

  if (activeRecCmd == '1' || activeRecCmd == '2') {
    // Calculate straight-line distance traveled since segment started
    float dx = poseX - segStartX;
    float dy = poseY - segStartY;
    float dist = sqrt(dx * dx + dy * dy);

    // Ignore accidental micro-taps under 2 cm (0.02 m)
    if (dist >= 0.02f) {
      wp.action = ACT_DRIVE;
      wp.value  = (activeRecCmd == '1') ? dist : -dist;
      wp.speed  = CRUISE_SPEED_MPS; // Match your calibrated cruise speed
    }
  } 
  else if (activeRecCmd == '4' || activeRecCmd == '5') {
    // Calculate angle rotated since segment started (convert radians -> degrees)
    float dThetaRad = poseTheta - segStartTheta;
    float deg = degrees(abs(dThetaRad));

    // Ignore accidental micro-taps under 3 degrees
    if (deg >= 3.0f) {
      wp.action = ACT_TURN;
      wp.value  = (activeRecCmd == '4') ? deg : -deg; // + CCW Left, - CW Right
      //wp.speed  = 2.0f; // Match your calibrated turn speed
      wp.speed  = 1.85f; // Match your calibrated turn speed
    }
  }

  // Save valid waypoint into the struct array
  if (wp.action != ACT_NONE) {
    currentTrip.steps[currentTrip.count] = wp;
    currentTrip.count++;

    Serial.print(F("WP #"));
    Serial.print(currentTrip.count);
    Serial.print(wp.action == ACT_DRIVE ? F(" DRV: ") : F(" TRN: "));
    Serial.println(wp.value, 2);
  }
}

void onNanoCommandReceived(char cmd) {
  // If recording and the driver changed direction or pressed Stop ('3')
  if (isRecording && cmd != activeRecCmd) {
    finalizeCurrentSegment();

    // Snapshot new starting pose for the next segment
    segStartX     = poseX;
    segStartY     = poseY;
    segStartTheta = poseTheta;
    activeRecCmd  = cmd;
  }

  // Execute the motor command normally
  handleCommand(cmd);
}

void stopTripRecording() {
  if (isRecording) {
    finalizeCurrentSegment();
    isRecording  = false;
    FinishedTrip = true;    
    activeRecCmd = '3';
    Serial.print(F("REC Stopped. Total WPs: "));
    Serial.println(currentTrip.count);
    //bool b = saveTripCSV(gFilename);
    bool b = saveTripBIN(gFilename);
  }
}

void resetToModeZero() {
  // 1. If we were recording, finalize any active leg before stopping
  if (isRecording) {
    stopTripRecording();
  }

  // 2. Stop motors & reset PID integrals immediately
  targetLinearVel  = 0.0f;
  targetAngularVel = 0.0f;
  integral_L = 0.0f; prevError_L = 0.0f;
  integral_R = 0.0f; prevError_R = 0.0f;
  setBTS7960Motor(L_RPWM, L_LPWM, 0);
  setBTS7960Motor(R_RPWM, R_LPWM, 0);

  // 3. Clear odometry pose & encoder counters
  noInterrupts();
  encoderTicks[0] = 0;
  encoderTicks[1] = 0;
  interrupts();
  prevEncoderTicks[0] = 0;
  prevEncoderTicks[1] = 0;
  moveStartTicksL     = 0;
  moveStartTicksR     = 0;

  poseX     = 0.0f;
  poseY     = 0.0f;
  poseTheta = 0.0f;

  // 4. Clear active trip & command states
  currentTrip.count = 0;
  isRecording       = false;
  activeRecCmd      = '3';
  currentCmd        = '3';
  currentMode       = '0';

  //dbg
  //Serial.println(F("MODE 0: Reset complete. Waiting for keypad."));
  GotKeypad = false;
}

// ==========================================
// BINARY SAVE & LOAD (Direct Struct Dump)
// ==========================================
bool saveTripBIN(char *filename) {

    if (!SD.begin(CS))
    {
      clearLCD();
      lcd.print(F("SD CARD Failure"));
      delay(10000);
      return false;
    }
    else
    {    
      clearLCD();
      lcd.print(F("SD CARD..."));
      lcd.setCursor(0,1);
      lcd.print(F("Initialized"));
      delay(1000);
      clearLCD();
      lcd.print(F("Saving trip..."));
      delay(1000);
  }    
    
  if (SD.exists(filename)) {
    SD.remove(filename);
  }

  File file = SD.open(filename, FILE_WRITE);
  if (!file) {
    Serial.println(F("SD BIN Write Error"));
    return false;
  }

  // Cast struct address to a byte pointer and write exact memory block
  size_t written = file.write((const uint8_t*)&currentTrip, sizeof(TripRecord));
  file.close();

  bool ok = (written == sizeof(TripRecord));
  Serial.println(ok ? F("Saved BIN OK") : F("BIN Size Mismatch"));
  return ok;
}

bool loadTripBIN(char *filename) {

    if (!SD.begin(CS))
    {
      clearLCD();
      lcd.print(F("SD CARD Failure"));
      delay(10000);
      return false;
    }
    else
    {    
      clearLCD();
      lcd.print(F("SD CARD Initialized"));
      delay(1000);
      clearLCD();
      lcd.print(F("Loading trip..."));
      delay(1000);
  }    
      
  File file = SD.open(filename, FILE_READ);
  if (!file) {
    Serial.println(F("SD BIN Not Found"));
    return false;
  }

  // Read exact memory block straight back into currentTrip struct
  size_t bytesRead = file.read((uint8_t*)&currentTrip, sizeof(TripRecord));
  file.close();

  if (bytesRead != sizeof(TripRecord) || currentTrip.count > MAX_WAYPOINTS) {
    currentTrip.count = 0;
    Serial.println(F("BIN Corrupt/Invalid"));
    return false;
  }

  Serial.print(F("Loaded BIN WPs: "));
  Serial.println(currentTrip.count);
  return true;
}

// Polls Serial3 in Manual / Record modes ('A' and 'B') to track 30 cm front danger zone
void updateFrontObstacleFlag() {
  char piCmd = checkSerial(Serial3);
  if (piCmd == 'D') {
    if (!frontBlocked) {
      frontBlocked = true;
      stopMotorsCleanly();
      Serial.println(F("HALT: Front obstacle <= 30cm! Backup ('2') only."));
    }
  } else if (piCmd == 'C') {
    if (frontBlocked) {
      frontBlocked = false;
      Serial.println(F("CLEAR: Front obstacle > 30cm. All directions unlocked."));
    }
  }
}

void loop() {

  if (GotKeypad == true)
  {
    switch (currentMode)       
    {
    case 'N': // SLAM Mapping (Nano Remote) + Nav2 Autonomous (/cmd_vel)
    {      
      pollPiNavSerial();
      unsigned long now = micros();
      if (now - lastLoopMicros >= 250UL) {
        float dt = (now - lastLoopMicros) / 1000000.0f;
        lastLoopMicros = now;
        bool b = UDCforPi(dt);        
      }           

      char nanoCmd = checkSerial(Serial2);
      if (nanoCmd != '3' && nanoCmd != '\0') {
        if (nanoCmd == CMD_EXIT_MODE0) {
          frontBlocked = false;
          resetToModeZero();
          break;
        }
        if (frontBlocked && (nanoCmd == '1' || nanoCmd == '4' || nanoCmd == '5')) {
          stopMotorsCleanly();
        } else {
          handleCommand(nanoCmd);
        }
      }

      if ((millis() - lastCmdTimeMs > CMD_WATCHDOG_MS) &&
          (millis() - lastNavVelMs  > NAV_VEL_WATCHDOG_MS)) {
        targetLinearVel  = 0.0f;
        targetAngularVel = 0.0f;
      }
      break;
    }      
    case 'A':
    {
      // 1. Update frontBlocked flag from Pi ('D' = Halt, 'C' = Clear)
      updateFrontObstacleFlag();

      // 2. Read Nano wireless remote (Serial2)
      char nanoCmd = checkSerial(Serial2);
      if (nanoCmd != '\0') {
        if (nanoCmd == CMD_EXIT_MODE0) {
          frontBlocked = false;
          resetToModeZero();
          break;
        }

        if (frontBlocked) {
          // Only allow Backup ('2') or Stop ('3') while front obstacle is <= 30 cm
          if (nanoCmd == '2' || nanoCmd == '3') {
            handleCommand(nanoCmd);
            // (If in case 'B', log waypoint here as usual)
          } else {
            // Reject Forward ('1') and Turns ('4','5') while blocked
            stopMotorsCleanly();
          }
        } else {
          // Path is clear (> 30 cm): allow all directions freely
          handleCommand(nanoCmd);
          // (If in case 'B', log waypoint here as usual)
        }
      }

      // 3. Keep 50 Hz PID & Odometry loop running continuously
      unsigned long now = micros();
      if (now - lastLoopMicros >= LOOP_INTERVAL_US) {
        float dt = (now - lastLoopMicros) / 1000000.0f;
        lastLoopMicros = now;
        updateDriveControl(dt);
      }
      break;
    }
      case 'B':      // Record Trip
      {
        // 1. Check for incoming single-char commands from the Arduino Nano on Serial2
        while (Serial2.available() > 0)
        {      
          char incoming = Serial2.read();
          // Ignore newline/carriage return characters if sent
          if (incoming == '1' || incoming == '2' || incoming == '3' || incoming == '4' || incoming == '5')
          {
            onNanoCommandReceived(incoming);
          } else if (incoming == CMD_EXIT_MODE0) resetToModeZero();
        }

        // 2. Safety Watchdog: Stop motors if no command received from Nano within 500 ms
        if (currentCmd != '3' && (millis() - lastCmdTimeMs > CMD_WATCHDOG_MS))
        {
          handleCommand('3');
        }

        // 3. Run the 50 Hz PID & Odometry loop continuously
        unsigned long now = micros();
        if (now - lastLoopMicros >= LOOP_INTERVAL_US)
        {
          float dt = (now - lastLoopMicros) / 1000000.0f;
          lastLoopMicros = now;
          updateDriveControl(dt);
        }        
        break;            
      }
      case 'C':     // Replay trip            
      {
        //bool r = loadTripCSV(gFilename);
        bool r = loadTripBIN(gFilename);
        replayCurrentTrip();
        resetToModeZero();
        break;
      }
    }            
   }
  else { GotKeypad = GetKeypad(); }
}
