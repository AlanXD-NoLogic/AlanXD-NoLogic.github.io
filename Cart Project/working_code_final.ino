#include <math.h>

// ==========================================
// 1. PROJECT PARAMETERS
// ==========================================

const float TARGET_DISTANCE_FT = 10.0;

const float WHEEL_DIAMETER = 0.127;  // 5 inches
const float COUNTS_PER_REV = 240.0;

const float ACCEL = 0.65;  // m/s^2
const float DECEL = 0.65;  // m/s^2

const float KP = 250.0;

const float DIST_TOL = 0.02;   // m
const float SPEED_TOL = 0.05;  // m/s

const int DT_MS = 50;

const unsigned long PAUSE_MS = 400;  // pausa entre la ida y la vuelta (ms)

// Si el coche se queda parado cerca del final sin llegar a DIST_TOL,
// se considera que ha llegado y se pasa a frenar/girar igualmente
const float STALL_ZONE = 0.10;           // m
const unsigned long STALL_TIME_MS = 300; // ms

// ==========================================
// 2. PIN CONNECTIONS
// ==========================================

const int MOTOR_A = 10;
const int MOTOR_B = 11;

const int ENCODER_A = 2;
const int ENCODER_B = 3;

// ==========================================
// 3. DISTANCE CONVERSIONS
// ==========================================

const float TARGET_DISTANCE =
  TARGET_DISTANCE_FT * 0.3048;

const float WHEEL_CIRCUMFERENCE =
  PI * WHEEL_DIAMETER;

const float METERS_PER_COUNT =
  WHEEL_CIRCUMFERENCE / COUNTS_PER_REV;

// ==========================================
// 4. VARIABLES
// ==========================================

volatile long counter = 0;

long previousCount = 0;

float position = 0;
float measuredSpeed = 0;
float targetSpeed = 0;

float remaining = 0;

int direction = 1;
int PWM = 0;

bool stopping = false;
bool finished = false;

unsigned long previousTime;
unsigned long startTime;
unsigned long stallStart = 0;

// ==========================================
// 5. ENCODER INTERRUPT
// ==========================================

void myFunction() {

  if (digitalRead(ENCODER_B) == HIGH)
    counter++;
  else
    counter--;
}

// ==========================================
// 6. MOTOR CONTROL
// ==========================================

void setMotor(int command) {

  command = constrain(command, -255, 255);

  if (command > 0) {

    analogWrite(MOTOR_B, 0);
    analogWrite(MOTOR_A, command);

  }

  else if (command < 0) {

    analogWrite(MOTOR_A, 0);
    analogWrite(MOTOR_B, -command);

  }

  else {

    analogWrite(MOTOR_A, 0);
    analogWrite(MOTOR_B, 0);

  }
}

// ==========================================
// 7. SETUP
// ==========================================

void setup() {

  pinMode(MOTOR_A, OUTPUT);
  pinMode(MOTOR_B, OUTPUT);

  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_A),
    myFunction,
    RISING
  );

  Serial.begin(9600);

  setMotor(0);

  Serial.println("BAR PROJECT - PINS 10 AND 11");

  delay(3000);

  noInterrupts();
  counter = 0;
  interrupts();

  previousTime = millis();
  startTime = millis();

  Serial.println(
    "Time,Direction,Position,TargetSpeed,MeasuredSpeed,PWM"
  );
}

// ==========================================
// 8. MAIN LOOP
// ==========================================

void loop() {

  if (finished) {

    setMotor(0);
    return;

  }

  // Safety stop after 30 seconds

  if (millis() - startTime > 30000UL) {

    setMotor(0);
    finished = true;

    Serial.println("TIMEOUT");

    return;
  }

  // ----------------------------------------
  // Read encoder
  // ----------------------------------------

  noInterrupts();
  long currentCount = counter;
  interrupts();

  unsigned long currentTime = millis();

  float dt =
    (currentTime - previousTime) / 1000.0;

  if (dt <= 0)
    return;

  // ----------------------------------------
  // Calculate position and velocity
  // ----------------------------------------

  position = currentCount * METERS_PER_COUNT;

  measuredSpeed =
    (currentCount - previousCount)
- METERS_PER_COUNT / dt;

  previousCount = currentCount;
  previousTime = currentTime;

  // ----------------------------------------
  // Calculate remaining distance
  // ----------------------------------------

  if (direction == 1)
    remaining = TARGET_DISTANCE - position;
  else
    remaining = position;

  remaining = max(remaining, 0.0f);

  // ----------------------------------------
  // Generate velocity profile
  // ----------------------------------------

  if (remaining <= DIST_TOL)
    stopping = true;

  // Protección: atascado cerca del final -> se da por llegado
  if (!stopping &&
      remaining < STALL_ZONE &&
      abs(measuredSpeed) <= SPEED_TOL) {

    if (stallStart == 0)
      stallStart = millis();

    if (millis() - stallStart > STALL_TIME_MS)
      stopping = true;
  }
  else {
    stallStart = 0;
  }

  if (!stopping) {

    float accelerationSpeed =
      abs(targetSpeed) + ACCEL * dt;

    float brakingSpeed =
      sqrt(2.0 * DECEL * remaining);

    if (accelerationSpeed < brakingSpeed)
      targetSpeed = direction * accelerationSpeed;

    else
      targetSpeed = direction * brakingSpeed;

  }

  else {

    targetSpeed = 0;

  }

  // ----------------------------------------
  // Proportional controller
  // ----------------------------------------

  float error = targetSpeed - measuredSpeed;

  PWM = constrain(
    KP * error,
    -255.0,
    255.0
  );

  setMotor(PWM);

  // ----------------------------------------
  // Stop and change direction
  // ----------------------------------------

  if (stopping &&
      abs(measuredSpeed) <= SPEED_TOL) {

    setMotor(0);

    delay(PAUSE_MS);

    noInterrupts();
    long stoppedCount = counter;
    interrupts();

    position = stoppedCount * METERS_PER_COUNT;

    // (Eliminada la comprobación de tolerancia que paraba el coche
    //  si al final de la ida no estaba a menos de 2 cm del objetivo.
    //  Ahora vuelve SIEMPRE, esté donde esté.)

    if (direction == 1) {

      direction = -1;
      stopping = false;
      targetSpeed = 0;
      stallStart = 0;

      previousCount = stoppedCount;
      previousTime = millis();

    }

    else {

      finished = true;

      Serial.println("FINISHED");

    }
  }

  // ----------------------------------------
  // Serial Monitor
  // ----------------------------------------

  Serial.print((millis() - startTime) / 1000.0);
  Serial.print(",");

  Serial.print(direction);
  Serial.print(",");

  Serial.print(position, 4);
  Serial.print(",");

  Serial.print(targetSpeed, 4);
  Serial.print(",");

  Serial.print(measuredSpeed, 4);
  Serial.print(",");

  Serial.println(PWM);

  delay(DT_MS);
}