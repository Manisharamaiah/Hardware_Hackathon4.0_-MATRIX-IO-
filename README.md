#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ============================================================
// MATRIX_IO - PIN CONFIGURATION
// ============================================================

#define OLED_SDA 4
#define OLED_SCL 5

#define ULTRASONIC_TRIG 14
#define ULTRASONIC_ECHO 15

#define START_LIMIT 18
#define END_LIMIT 19

#define ENCODER_CLK 6
#define ENCODER_DT 7

#define LASER_PIN 2
#define SOLAR_PIN 1

#define MOTOR_IN1 20
#define MOTOR_IN2 21
#define MOTOR_IN3 22
#define MOTOR_IN4 23

#define CAM_TX 16
#define CAM_RX 17

// ============================================================
// SETTINGS
// ============================================================

#define MOTOR_STEP_INTERVAL_US 800

#define INITIAL_RUN_TIME_MS 3000

#define ROTARY_COUNTS_PER_CM 4.0
#define LASER_CM_PER_SECOND (15.0 / 8.0)

// Ultrasonic fixed reference
#define ULTRASONIC_INTERVAL_MS 40
#define ULTRASONIC_BASELINE_CM 9.37f
#define ULTRASONIC_VARIATION_CM 2.0f

// Object detection confirmation
#define OBJECT_CONFIRMATIONS 2

// Object clear/rearming confirmation
#define OBJECT_CLEAR_THRESHOLD_CM 1.0f
#define OBJECT_CLEAR_CONFIRMATIONS 3

#define SWITCH_DEBOUNCE_MS 20
#define OLED_INTERVAL_MS 200
#define RESULT_DISPLAY_MS 4000

#define RETURN_EXTRA_STEPS 300

// ============================================================
// OLED AND CAMERA
// ============================================================

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  -1
);

HardwareSerial CameraSerial(1);

// ============================================================
// SYSTEM STATES
// ============================================================

enum SystemState {
  WAIT_FOR_OBJECT,
  INITIAL_MOTOR_RUN,
  WAIT_FOR_START_SWITCH,
  MEASURE_OBJECT,
  RETURN_HOME,
  SHOW_RESULTS
};

SystemState systemState = WAIT_FOR_OBJECT;

// ============================================================
// STEPPER MOTOR
// ============================================================

const uint8_t halfStepSequence[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};

int motorIndex = 0;

long motorStepsMoved = 0;
long motorStepsReturned = 0;

unsigned long lastMotorStepTime = 0;
unsigned long initialMotorStartTime = 0;
unsigned long resultStartTime = 0;

bool motorEnabled = false;

// ============================================================
// ENCODER
// ============================================================

volatile long encoderCount = 0;

long rotaryStartCount = 0;
long rotaryEndCount = 0;

// ============================================================
// MEASUREMENTS
// ============================================================

float rotaryMeasurement = 0;
float laserMeasurement = 0;
float averageMeasurement = 0;

float solarBaseline = 0;

unsigned long laserStartTime = 0;
unsigned long laserBlockedTime = 0;

bool laserBlocked = false;

// ============================================================
// CAMERA
// ============================================================

String cameraClass = "UNKNOWN";
String cameraBuffer = "";

bool cameraStarted = false;
bool cameraClassCounted = false;

// ============================================================
// COUNTERS
// ============================================================

unsigned long boxCount = 0;
unsigned long sheetCount = 0;
unsigned long objectCount = 0;

// ============================================================
// ULTRASONIC SENSOR
// ============================================================

volatile unsigned long echoRiseTime = 0;
volatile unsigned long echoFallTime = 0;

volatile bool echoComplete = false;

unsigned long lastUltrasonicTrigger = 0;

unsigned long ultrasonicReadingNumber = 0;
unsigned long lastProcessedReading = 0;

float ultrasonicDistance = -1.0f;
float ultrasonicDifference = 0.0f;

unsigned int variationConfirmations = 0;

// Continuous object rearming
bool objectArmed = true;
unsigned int clearConfirmations = 0;

// ============================================================
// LIMIT SWITCHES
// ============================================================

struct SwitchData {
  bool stable;
  bool previous;
  unsigned long changedAt;
};

SwitchData startSwitch = {HIGH, HIGH, 0};
SwitchData endSwitch = {HIGH, HIGH, 0};

// ============================================================
// OLED
// ============================================================

unsigned long lastOLEDUpdate = 0;

// ============================================================
// FUNCTION PROTOTYPES
// ============================================================

bool readSwitch(uint8_t pin, SwitchData &sw);

void motorForwardService();
void motorReverseService();

void ultrasonicService();
void cameraService();
void laserService();
void oledService();

void startMeasurement();
void finishMeasurement();
void resetObjectData();

// ============================================================
// ENCODER INTERRUPT
// ============================================================

void IRAM_ATTR encoderISR() {

  bool clk = digitalRead(ENCODER_CLK);
  bool dt = digitalRead(ENCODER_DT);

  if (clk == dt) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

// ============================================================
// ULTRASONIC INTERRUPT
// ============================================================

void IRAM_ATTR echoISR() {

  if (digitalRead(ULTRASONIC_ECHO)) {

    echoRiseTime = micros();
    echoComplete = false;

  } else {

    if (echoRiseTime != 0) {

      echoFallTime = micros();
      echoComplete = true;
    }
  }
}

// ============================================================
// LIMIT SWITCH READING
// ============================================================

bool readSwitch(uint8_t pin, SwitchData &sw) {

  bool reading = digitalRead(pin);

  if (reading != sw.previous) {

    sw.previous = reading;
    sw.changedAt = millis();
  }

  if (millis() - sw.changedAt >= SWITCH_DEBOUNCE_MS) {

    sw.stable = reading;
  }

  return sw.stable == LOW;
}

// ============================================================
// MOTOR OUTPUT
// ============================================================

void motorOutput(int index) {

  digitalWrite(MOTOR_IN1, halfStepSequence[index][0]);
  digitalWrite(MOTOR_IN2, halfStepSequence[index][1]);
  digitalWrite(MOTOR_IN3, halfStepSequence[index][2]);
  digitalWrite(MOTOR_IN4, halfStepSequence[index][3]);

  motorEnabled = true;
}

// ============================================================
// MOTOR STOP
// ============================================================

void motorOff() {

  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, LOW);

  motorEnabled = false;
}

// ============================================================
// FORWARD MOTOR SERVICE
// ============================================================

void motorForwardService() {

  unsigned long now = micros();

  if (now - lastMotorStepTime < MOTOR_STEP_INTERVAL_US) {
    return;
  }

  lastMotorStepTime = now;

  motorIndex--;

  if (motorIndex < 0) {
    motorIndex = 7;
  }

  motorOutput(motorIndex);

  motorStepsMoved++;
}

// ============================================================
// REVERSE MOTOR SERVICE
// ============================================================

void motorReverseService() {

  if (motorStepsReturned >= motorStepsMoved) {

    motorOff();

    Serial.println("RETURN MOVEMENT COMPLETED");

    systemState = SHOW_RESULTS;

    resultStartTime = millis();

    return;
  }

  unsigned long now = micros();

  if (now - lastMotorStepTime < MOTOR_STEP_INTERVAL_US) {
    return;
  }

  lastMotorStepTime = now;

  motorIndex++;

  if (motorIndex > 7) {
    motorIndex = 0;
  }

  motorOutput(motorIndex);

  motorStepsReturned++;
}

// ============================================================
// ULTRASONIC DISTANCE MEASUREMENT
// ============================================================

void ultrasonicService() {

  unsigned long now = millis();

  if (now - lastUltrasonicTrigger >=
      ULTRASONIC_INTERVAL_MS) {

    lastUltrasonicTrigger = now;

    noInterrupts();

    echoComplete = false;
    echoRiseTime = 0;

    interrupts();

    digitalWrite(ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);

    digitalWrite(ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);

    digitalWrite(ULTRASONIC_TRIG, LOW);
  }

  bool completed = false;

  unsigned long rise = 0;
  unsigned long fall = 0;

  noInterrupts();

  if (echoComplete) {

    completed = true;

    rise = echoRiseTime;
    fall = echoFallTime;

    echoComplete = false;
    echoRiseTime = 0;
  }

  interrupts();

  if (completed && fall >= rise) {

    unsigned long duration = fall - rise;

    float distance = duration * 0.0343f / 2.0f;

    if (distance >= 2.0f && distance <= 400.0f) {

      ultrasonicDistance = distance;

      ultrasonicReadingNumber++;
    }
  }
}

// ============================================================
// OBJECT DETECTION AND CONTINUOUS REARMING
// ============================================================

bool objectDetected() {

  // Process each reading only once
  if (ultrasonicReadingNumber == lastProcessedReading) {
    return false;
  }

  lastProcessedReading = ultrasonicReadingNumber;

  // Absolute difference: detects nearer and farther objects
  ultrasonicDifference =
    fabsf(ultrasonicDistance - ULTRASONIC_BASELINE_CM);

  Serial.print("ULTRASONIC: ");
  Serial.print(ultrasonicDistance, 2);

  Serial.print(" cm | DIFFERENCE: ");
  Serial.print(ultrasonicDifference, 2);

  Serial.print(" cm | ");

  // ----------------------------------------------------------
  // WAIT FOR PREVIOUS OBJECT TO CLEAR
  // ----------------------------------------------------------

  if (!objectArmed) {

    if (ultrasonicDifference <
        OBJECT_CLEAR_THRESHOLD_CM) {

      clearConfirmations++;

      Serial.print("CLEAR READING: ");
      Serial.println(clearConfirmations);

      if (clearConfirmations >=
          OBJECT_CLEAR_CONFIRMATIONS) {

        objectArmed = true;

        clearConfirmations = 0;

        variationConfirmations = 0;

        Serial.println("--------------------------------");
        Serial.println("PREVIOUS OBJECT CLEARED");
        Serial.println("READY FOR NEXT OBJECT");
        Serial.println("--------------------------------");
      }

    } else {

      clearConfirmations = 0;

      Serial.println("WAITING FOR PREVIOUS OBJECT TO CLEAR");
    }

    return false;
  }

  // ----------------------------------------------------------
  // NORMAL OBJECT DETECTION
  // ----------------------------------------------------------

  if (ultrasonicDifference >=
      ULTRASONIC_VARIATION_CM) {

    variationConfirmations++;

    Serial.print("OBJECT CANDIDATE: ");
    Serial.println(variationConfirmations);

  } else {

    variationConfirmations = 0;

    Serial.println("NO OBJECT");
  }

  // ----------------------------------------------------------
  // CONFIRM OBJECT
  // ----------------------------------------------------------

  if (variationConfirmations >= OBJECT_CONFIRMATIONS) {

    variationConfirmations = 0;

    // Lock detection until this object has cleared
    objectArmed = false;

    clearConfirmations = 0;

    Serial.println();
    Serial.println("========== OBJECT DETECTED ==========");

    return true;
  }

  return false;
}

// ============================================================
// CAMERA SERVICE
// ============================================================

void cameraService() {

  while (CameraSerial.available()) {

    char c = CameraSerial.read();

    if (c == '\n' || c == '\r') {

      cameraBuffer.trim();

      if (cameraBuffer == "BOX" ||
          cameraBuffer == "SHEET") {

        cameraClass = cameraBuffer;

        if (!cameraClassCounted) {

          if (cameraClass == "BOX") {
            boxCount++;
          } else {
            sheetCount++;
          }

          cameraClassCounted = true;
        }

        Serial.print("CAMERA: ");
        Serial.println(cameraClass);

        Serial.print("BOX COUNT: ");
        Serial.println(boxCount);

        Serial.print("SHEET COUNT: ");
        Serial.println(sheetCount);
      }

      cameraBuffer = "";
    }

    else if (cameraBuffer.length() < 20) {

      cameraBuffer += c;
    }
  }
}

// ============================================================
// CAMERA START
// ============================================================

void startCamera() {

  cameraClass = "UNKNOWN";
  cameraBuffer = "";

  cameraStarted = true;
  cameraClassCounted = false;

  CameraSerial.println("START");

  Serial.println("CAMERA STARTED");
}

// ============================================================
// CAMERA STOP
// ============================================================

void stopCamera() {

  if (cameraStarted) {

    CameraSerial.println("STOP");

    cameraStarted = false;
  }

  Serial.println("CAMERA STOPPED");
}

// ============================================================
// RESET OBJECT MEASUREMENTS
// ============================================================

void resetObjectData() {

  noInterrupts();

  encoderCount = 0;

  interrupts();

  rotaryStartCount = 0;
  rotaryEndCount = 0;

  rotaryMeasurement = 0;
  laserMeasurement = 0;
  averageMeasurement = 0;

  laserBlockedTime = 0;
  laserBlocked = false;

  cameraClass = "UNKNOWN";
  cameraBuffer = "";

  cameraClassCounted = false;
}

// ============================================================
// START MEASUREMENT
// ============================================================

void startMeasurement() {

  resetObjectData();

  noInterrupts();

  rotaryStartCount = encoderCount;

  interrupts();

  digitalWrite(LASER_PIN, HIGH);

  startCamera();

  Serial.println();
  Serial.println("MEASUREMENT STARTED");
  Serial.println("LASER ON");
}

// ============================================================
// LASER SERVICE
// ============================================================

void laserService() {

  int sensorValue = analogRead(SOLAR_PIN);

  // Assumes ADC falls when laser beam is blocked
  bool beamInterrupted =
    sensorValue < (solarBaseline * 0.92f);

  if (beamInterrupted && !laserBlocked) {

    laserBlocked = true;

    laserStartTime = millis();

    Serial.println("LASER BLOCKED");
  }

  if (!beamInterrupted && laserBlocked) {

    laserBlocked = false;

    unsigned long duration =
      millis() - laserStartTime;

    laserBlockedTime += duration;
  }
}

// ============================================================
// FINISH MEASUREMENT
// ============================================================

void finishMeasurement() {

  stopCamera();

  if (laserBlocked) {

    laserBlockedTime +=
      millis() - laserStartTime;

    laserBlocked = false;
  }

  digitalWrite(LASER_PIN, LOW);

  noInterrupts();

  rotaryEndCount = encoderCount;

  interrupts();

  long countDifference =
    rotaryEndCount - rotaryStartCount;

  rotaryMeasurement =
    fabsf((float)countDifference) /
    ROTARY_COUNTS_PER_CM;

  laserMeasurement =
    (laserBlockedTime / 1000.0f) *
    LASER_CM_PER_SECOND;

  // Calculate average
  int valid = 0;

  float total = 0;

  if (rotaryMeasurement > 0) {

    total += rotaryMeasurement;
    valid++;
  }

  if (laserMeasurement > 0) {

    total += laserMeasurement;
    valid++;
  }

  averageMeasurement =
    valid > 0 ? total / valid : 0;

  objectCount++;

  // Print results
  Serial.println();
  Serial.println("========== MATRIX_IO ==========");

  Serial.print("OBJECT TYPE: ");
  Serial.println(cameraClass);

  Serial.print("ROTARY: ");
  Serial.print(rotaryMeasurement, 2);
  Serial.println(" cm");

  Serial.print("LASER: ");
  Serial.print(laserMeasurement, 2);
  Serial.println(" cm");

  Serial.print("AVERAGE: ");
  Serial.print(averageMeasurement, 2);
  Serial.println(" cm");

  Serial.print("LASER TIME: ");
  Serial.print(laserBlockedTime);
  Serial.println(" ms");

  Serial.print("OBJECT COUNT: ");
  Serial.println(objectCount);

  Serial.print("BOX COUNT: ");
  Serial.println(boxCount);

  Serial.print("SHEET COUNT: ");
  Serial.println(sheetCount);

  Serial.println("===============================");
}

// ============================================================
// OLED SERVICE
// ============================================================

void oledService() {

  if (millis() - lastOLEDUpdate < OLED_INTERVAL_MS) {
    return;
  }

  lastOLEDUpdate = millis();

  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.println("MATRIX_IO");

  display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

  switch (systemState) {

    case WAIT_FOR_OBJECT:

      display.setCursor(0, 18);

      if (!objectArmed) {

        display.println("CLEAR PREVIOUS OBJ");

        display.setCursor(0, 32);
        display.print("CLEAR: ");
        display.print(clearConfirmations);
        display.print("/");
        display.println(OBJECT_CLEAR_CONFIRMATIONS);

      } else {

        display.println("WAITING FOR OBJECT");

        display.setCursor(0, 32);
        display.print("DIST: ");

        if (ultrasonicDistance > 0) {
          display.print(ultrasonicDistance, 1);
          display.println(" cm");
        } else {
          display.println("READING...");
        }
      }

      display.setCursor(0, 46);
      display.print("BOX:");
      display.print(boxCount);

      display.print(" SHEET:");
      display.println(sheetCount);

      break;

    case INITIAL_MOTOR_RUN:

      display.setCursor(0, 22);
      display.println("OBJECT DETECTED");

      display.setCursor(0, 40);
      display.println("MOTOR RUNNING");

      break;

    case WAIT_FOR_START_SWITCH:

      display.setCursor(0, 20);
      display.println("MOTOR STOPPED");

      display.setCursor(0, 37);
      display.println("WAITING START");

      break;

    case MEASURE_OBJECT:

      display.setCursor(0, 16);
      display.println("MEASURING OBJECT");

      display.setCursor(0, 29);
      display.print("TYPE: ");
      display.println(cameraClass);

      display.setCursor(0, 42);
      display.print("ROT: ");
      display.print(rotaryMeasurement, 1);
      display.println(" cm");

      display.setCursor(0, 53);
      display.println("LASER ACTIVE");

      break;

    case RETURN_HOME:

      display.setCursor(0, 25);
      display.println("RETURNING HOME");

      display.setCursor(0, 42);
      display.print("STEPS: ");
      display.println(motorStepsReturned);

      break;

    case SHOW_RESULTS:

      display.setCursor(0, 13);
      display.print("TYPE: ");
      display.println(cameraClass);

      display.setCursor(0, 25);
      display.print("ROT: ");
      display.print(rotaryMeasurement, 1);
      display.println(" cm");

      display.setCursor(0, 37);
      display.print("LAS: ");
      display.print(laserMeasurement, 1);
      display.println(" cm");

      display.setCursor(0, 49);
      display.print("AVG: ");
      display.print(averageMeasurement, 1);
      display.println(" cm");

      break;
  }

  display.display();
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);

  if (!display.begin(
        SSD1306_SWITCHCAPVCC,
        0x3C
      )) {

    Serial.println("OLED NOT FOUND");
  }

  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 20);
  display.println("MATRIX_IO");
  display.display();

  // Ultrasonic sensor
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);

  digitalWrite(ULTRASONIC_TRIG, LOW);

  attachInterrupt(
    digitalPinToInterrupt(ULTRASONIC_ECHO),
    echoISR,
    CHANGE
  );

  // Limit switches
  pinMode(START_LIMIT, INPUT_PULLUP);
  pinMode(END_LIMIT, INPUT_PULLUP);

  // Encoder
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_CLK),
    encoderISR,
    CHANGE
  );

  // Laser and solar sensor
  pinMode(LASER_PIN, OUTPUT);

  analogReadResolution(12);

  // Stepper
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_IN3, OUTPUT);
  pinMode(MOTOR_IN4, OUTPUT);

  motorOff();

  // Camera UART
  CameraSerial.begin(
    115200,
    SERIAL_8N1,
    CAM_RX,
    CAM_TX
  );

  // ----------------------------------------------------------
  // LASER SENSOR BASELINE CALIBRATION
  // ----------------------------------------------------------

  Serial.println("LASER CALIBRATION");

  digitalWrite(LASER_PIN, HIGH);

  delay(300);

  unsigned long laserTotal = 0;
  unsigned int laserSamples = 0;

  unsigned long laserCalibrationStart = millis();

  while (millis() - laserCalibrationStart < 1000) {

    laserTotal += analogRead(SOLAR_PIN);

    laserSamples++;

    delay(2);
  }

  if (laserSamples > 0) {

    solarBaseline =
      (float)laserTotal / laserSamples;
  }

  digitalWrite(LASER_PIN, LOW);

  Serial.print("LASER BASELINE: ");
  Serial.println(solarBaseline);

  // ----------------------------------------------------------
  // ULTRASONIC FIXED REFERENCE
  // ----------------------------------------------------------

  ultrasonicReadingNumber = 0;
  lastProcessedReading = 0;

  ultrasonicDistance = -1.0f;
  ultrasonicDifference = 0.0f;

  variationConfirmations = 0;

  objectArmed = true;
  clearConfirmations = 0;

  Serial.println();
  Serial.println("ULTRASONIC FIXED REFERENCE: 9.37 cm");
  Serial.println("OBJECT DETECTION THRESHOLD: 2.00 cm");
  Serial.println("OBJECT CLEAR THRESHOLD: 1.00 cm");
  Serial.println("CLEAR CONFIRMATIONS: 3");

  Serial.println();
  Serial.println("MATRIX_IO READY");
  Serial.println("WAITING FOR FIRST OBJECT");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  // Continuously run sensor and camera services
  ultrasonicService();

  cameraService();

  // Read switches
  bool startPressed = readSwitch(
    START_LIMIT,
    startSwitch
  );

  bool endPressed = readSwitch(
    END_LIMIT,
    endSwitch
  );

  // ==========================================================
  // SYSTEM STATE MACHINE
  // ==========================================================

  switch (systemState) {

    // --------------------------------------------------------
    // WAIT FOR OBJECT
    // --------------------------------------------------------

    case WAIT_FOR_OBJECT:

      motorOff();

      if (objectDetected()) {

        Serial.println("OBJECT DETECTED!");

        motorStepsMoved = 0;
        motorStepsReturned = 0;

        lastMotorStepTime = micros();

        initialMotorStartTime = millis();

        systemState = INITIAL_MOTOR_RUN;
      }

      break;

    // --------------------------------------------------------
    // INITIAL MOTOR RUN - 3 SECONDS
    // --------------------------------------------------------

    case INITIAL_MOTOR_RUN:

      motorForwardService();

      if (millis() - initialMotorStartTime >=
          INITIAL_RUN_TIME_MS) {

        motorOff();

        Serial.println("INITIAL 3 SECOND RUN COMPLETED");

        Serial.println("WAITING FOR START SWITCH");

        systemState = WAIT_FOR_START_SWITCH;
      }

      break;

    // --------------------------------------------------------
    // WAIT FOR START SWITCH
    // --------------------------------------------------------

    case WAIT_FOR_START_SWITCH:

      motorOff();

      if (startPressed) {

        Serial.println("START SWITCH PRESSED");

        startMeasurement();

        lastMotorStepTime = micros();

        systemState = MEASURE_OBJECT;
      }

      break;

    // --------------------------------------------------------
    // MEASURE OBJECT
    // --------------------------------------------------------

    case MEASURE_OBJECT:

      motorForwardService();

      laserService();

      if (endPressed) {

        Serial.println("END SWITCH PRESSED");

        motorOff();

        finishMeasurement();

        motorStepsReturned = 0;

        lastMotorStepTime = micros();

        systemState = RETURN_HOME;
      }

      break;

    // --------------------------------------------------------
    // RETURN HOME
    // --------------------------------------------------------

    case RETURN_HOME:

      motorReverseService();

      break;

    // --------------------------------------------------------
    // DISPLAY RESULTS AND PREPARE NEXT OBJECT
    // --------------------------------------------------------

    case SHOW_RESULTS:

      motorOff();

      if (millis() - resultStartTime >=
          RESULT_DISPLAY_MS) {

        Serial.println();
        Serial.println("================================");
        Serial.println("PROCESS COMPLETED");
        Serial.println("RESETTING FOR NEXT OBJECT");
        Serial.println("================================");

        // Reset motor movement for next object
        motorStepsMoved = 0;
        motorStepsReturned = 0;

        // Reset measurement values
        resetObjectData();

        // Keep objectArmed FALSE.
        // The previous object must clear the sensor first.
        clearConfirmations = 0;
        variationConfirmations = 0;

        Serial.println("WAITING FOR PREVIOUS OBJECT TO CLEAR");

        systemState = WAIT_FOR_OBJECT;
      }

      break;
  }

  // OLED update
  oledService();
}
