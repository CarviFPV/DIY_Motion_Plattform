// DIY 2DOF Motion Platform - Teensy 4.0 Firmware
// Hardware: Teensy 4.0, MPU6050 (I2C), 2x CL57T stepper drivers
//
// Pin assignments:
//   Roll  : STEP=2, DIR=3
//   Pitch : STEP=4, DIR=5
//   MPU6050: SDA=18, SCL=19  (Teensy 4.0 hardware I2C)
//   LED   : 13 (built-in)
//
// Serial protocol (115200 baud):
//   PC → Teensy : "roll,pitch\n"           (degrees, float)
//   Teensy → PC : "IMU:roll,pitch\n"       (degrees, float, 50Hz)

#include <Wire.h>
#include <AccelStepper.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// ============================================================
//  Configuration — edit to match your hardware
// ============================================================
#define SERIAL_BAUD          115200
#define SERIAL_TIMEOUT_MS    2000     // return to center after this long without data

#define STEPS_PER_DEGREE     100.0f   // tune after mechanical calibration
#define MAX_ROLL_DEG         20.0f    // ±20° software travel limit (roll)
#define MAX_PITCH_DEG        15.0f    // ±15° software travel limit (pitch)

#define MAX_SPEED            10000.0f // steps/sec
#define ACCELERATION         8000.0f  // steps/sec²

#define CAL_DEADBAND_DEG     0.5f     // calibration done when IMU within ±0.5°
#define CAL_PROP_GAIN        8.0f     // proportional nudge gain (steps = err * gain)
#define CAL_STEP_MAX         12       // max steps per calibration nudge

#define IMU_SEND_INTERVAL_MS 20       // send IMU data to PC every 20ms
#define LOOP_INTERVAL_MS     10       // main control loop: 100Hz

// ============================================================
//  Pin assignments
// ============================================================
#define ROLL_STEP_PIN   2
#define ROLL_DIR_PIN    3

#define PITCH_STEP_PIN  4
#define PITCH_DIR_PIN   5

#define ESTOP_PIN       8   // normally open button → GND when pressed
#define STATUS_LED_PIN  13

// ============================================================
//  Derived limits
// ============================================================
static const long MAX_ROLL_STEPS  = (long)(MAX_ROLL_DEG  * STEPS_PER_DEGREE);
static const long MAX_PITCH_STEPS = (long)(MAX_PITCH_DEG * STEPS_PER_DEGREE);

// ============================================================
//  State machine
// ============================================================
enum State { STATE_CALIBRATION = 0, STATE_RUNNING = 1 };
static State currentState = STATE_CALIBRATION;

// ============================================================
//  Hardware objects
// ============================================================
AccelStepper rollStepper(AccelStepper::DRIVER, ROLL_STEP_PIN, ROLL_DIR_PIN);
AccelStepper pitchStepper(AccelStepper::DRIVER, PITCH_STEP_PIN, PITCH_DIR_PIN);
Adafruit_MPU6050 mpu;

// ============================================================
//  IMU state
// ============================================================
static float imuRoll       = 0.0f;
static float imuPitch      = 0.0f;
static float imuRollPrev   = 0.0f;
static float imuPitchPrev  = 0.0f;

// ============================================================
//  Calibration state
// ============================================================
static bool rollCalDone  = false;
static bool pitchCalDone = false;

// ============================================================
//  Runtime state
// ============================================================
static unsigned long lastSerial  = 0;
static unsigned long lastIMUSend = 0;
static unsigned long lastLoop    = 0;
static bool timedOut             = false;

// Serial receive buffer
static char rxBuf[32];
static int  rxIdx = 0;

// ============================================================
//  Forward declarations
// ============================================================
void readIMU();
void runCalibration();
void runMotion();
void parseSerial();
void commandMotors(long rollSteps, long pitchSteps);
void sendIMUData();

// ============================================================
//  setup()
// ============================================================
void setup() {
    pinMode(ESTOP_PIN, INPUT_PULLUP);
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);

    Serial.begin(SERIAL_BAUD);
    // Give USB host up to 3s to enumerate (Teensy 4.0 USB serial)
    unsigned long t0 = millis();
    while (!Serial && (millis() - t0) < 3000) {}

    Wire.begin();
    Wire.setClock(400000);  // 400kHz I2C for faster MPU reads

    if (!mpu.begin()) {
        // Blink rapidly to signal MPU6050 fault — firmware halts here
        while (true) {
            digitalWrite(STATUS_LED_PIN, HIGH); delay(100);
            digitalWrite(STATUS_LED_PIN, LOW);  delay(100);
        }
    }
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    rollStepper.setMaxSpeed(MAX_SPEED);
    rollStepper.setAcceleration(ACCELERATION);
    rollStepper.setCurrentPosition(0);

    pitchStepper.setMaxSpeed(MAX_SPEED);
    pitchStepper.setAcceleration(ACCELERATION);
    pitchStepper.setCurrentPosition(0);

    lastLoop = millis();
}

// ============================================================
//  loop()
// ============================================================
void loop() {
    unsigned long now = millis();
    if ((now - lastLoop) < LOOP_INTERVAL_MS) return;
    lastLoop = now;

    readIMU();

    if (currentState == STATE_CALIBRATION) {
        runCalibration();
    } else {
        runMotion();
    }
}

// ============================================================
//  readIMU() — sample MPU6050, apply EMA low-pass filter
// ============================================================
void readIMU() {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float ax = a.acceleration.x;
    float ay = a.acceleration.y;
    float az = a.acceleration.z;

    float rawPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 180.0f / PI;
    float rawRoll  = atan2f(ay, az)                     * 180.0f / PI;

    // Exponential moving average: 90% previous, 10% new sample
    imuPitch = rawPitch * 0.1f + imuPitchPrev * 0.9f;
    imuRoll  = rawRoll  * 0.1f + imuRollPrev  * 0.9f;

    imuPitchPrev = imuPitch;
    imuRollPrev  = imuRoll;
}

// ============================================================
//  runCalibration() — nudge both axes toward level concurrently
// ============================================================
void runCalibration() {
    // Roll axis
    if (!rollCalDone) {
        if (fabsf(imuRoll) < CAL_DEADBAND_DEG) {
            rollStepper.setCurrentPosition(0);
            rollCalDone = true;
        } else {
            long nudge = (long)constrain(imuRoll * CAL_PROP_GAIN,
                                         -CAL_STEP_MAX, CAL_STEP_MAX);
            rollStepper.moveTo(rollStepper.currentPosition() - nudge);
        }
    }

    // Pitch axis
    if (!pitchCalDone) {
        if (fabsf(imuPitch) < CAL_DEADBAND_DEG) {
            pitchStepper.setCurrentPosition(0);
            pitchCalDone = true;
        } else {
            long nudge = (long)constrain(imuPitch * CAL_PROP_GAIN,
                                          -CAL_STEP_MAX, CAL_STEP_MAX);
            pitchStepper.moveTo(pitchStepper.currentPosition() + nudge);
        }
    }

    rollStepper.run();
    pitchStepper.run();

    // Blink LED slowly during calibration
    if ((millis() / 500) % 2 == 0) {
        digitalWrite(STATUS_LED_PIN, HIGH);
    } else {
        digitalWrite(STATUS_LED_PIN, LOW);
    }

    if (rollCalDone && pitchCalDone) {
        lastSerial = millis();
        currentState = STATE_RUNNING;
        digitalWrite(STATUS_LED_PIN, HIGH);  // solid on = running
    }
}

// ============================================================
//  runMotion() — parse MSFS commands, drive motors, send IMU
// ============================================================
void runMotion() {
    // Emergency stop: hold neutral while button is pressed
    if (digitalRead(ESTOP_PIN) == LOW) {
        commandMotors(0, 0);
        rollStepper.run();
        pitchStepper.run();
        if ((millis() - lastIMUSend) >= IMU_SEND_INTERVAL_MS) {
            lastIMUSend = millis();
            sendIMUData();
        }
        lastSerial = millis();  // prevent timeout while stopped
        return;
    }

    parseSerial();

    // Return to center when no data received for SERIAL_TIMEOUT_MS
    if ((millis() - lastSerial) > SERIAL_TIMEOUT_MS) {
        if (!timedOut) {
            commandMotors(0, 0);
            timedOut = true;
        }
    } else {
        timedOut = false;
    }

    rollStepper.run();
    pitchStepper.run();

    if ((millis() - lastIMUSend) >= IMU_SEND_INTERVAL_MS) {
        lastIMUSend = millis();
        sendIMUData();
    }
}

// ============================================================
//  parseSerial() — non-blocking char-by-char accumulator
// ============================================================
void parseSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            rxBuf[rxIdx] = '\0';
            rxIdx = 0;

            float parsedRoll, parsedPitch;
            if (sscanf(rxBuf, "%f,%f", &parsedRoll, &parsedPitch) == 2) {
                long rollSteps  = (long)(parsedRoll  * STEPS_PER_DEGREE);
                long pitchSteps = (long)(parsedPitch * STEPS_PER_DEGREE);
                commandMotors(rollSteps, pitchSteps);
                lastSerial = millis();
            }
            // Malformed packets are silently discarded
        } else {
            if (rxIdx < (int)(sizeof(rxBuf) - 1)) {
                rxBuf[rxIdx++] = c;
            } else {
                rxIdx = 0;  // buffer overflow — discard and reset
            }
        }
    }
}

// ============================================================
//  commandMotors() — clamp to software limits then moveTo()
// ============================================================
void commandMotors(long rollSteps, long pitchSteps) {
    rollSteps  = constrain(rollSteps,  -MAX_ROLL_STEPS,  MAX_ROLL_STEPS);
    pitchSteps = constrain(pitchSteps, -MAX_PITCH_STEPS, MAX_PITCH_STEPS);
    rollStepper.moveTo(rollSteps);
    pitchStepper.moveTo(pitchSteps);
}

// ============================================================
//  sendIMUData() — send actual platform orientation to PC
// ============================================================
void sendIMUData() {
    char buf[32];
    snprintf(buf, sizeof(buf), "IMU:%.2f,%.2f\n", imuRoll, imuPitch);
    Serial.print(buf);
}
