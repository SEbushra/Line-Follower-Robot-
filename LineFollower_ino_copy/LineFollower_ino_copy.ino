
#include <Arduino.h>

// ================= PIN CONFIGURATION (ESP32) =================

// Motor A
const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;

// Motor B
const int PWMB = 32;
const int BIN1 = 18;
const int BIN2 = 19;

// Motor driver
const int STBY = 17;

// Sensor multiplexer
const int SELECT_PINS[4] = {13, 14, 16, 4};
const int SENSOR_OUT = 34;

// Start button
const int START_BTN = 23;

// ================= SETTINGS =================

const int LINE_LEVEL = HIGH;

const int BASE_SPEED = 150;
const int SEARCH_SPEED = 100;

const float KP = 0.02;
const float KD = 0.10;

const unsigned long WINDOW_US = 5000;
const unsigned long JUNC_MIN_MS = 60;
const unsigned long LOST_MAX_MS = 3000;

const int JUNC_COUNT_TOLERANCE = 1;

// ================= VARIABLES =================

bool normalPattern[16];
bool currentPattern[16];

int normalCount = 0;

float lastError = 0;
float previousError = 0;

unsigned long stateStart = 0;

bool robotStopped = false;

enum RobotState
{
  FOLLOW,
  JUNCTION,
  LOST
};

RobotState state = FOLLOW;

// ================= SENSOR FUNCTIONS =================

void readPattern(bool sensors[16])
{
  for (int i = 0; i < 16; i++)
  {
    for (int bit = 0; bit < 4; bit++)
    {
      digitalWrite(SELECT_PINS[bit], (i >> bit) & 1);
    }

    delayMicroseconds(20);

    sensors[i] = (digitalRead(SENSOR_OUT) == LINE_LEVEL);
  }
}

int countSensors(bool sensors[16])
{
  int count = 0;

  for (int i = 0; i < 16; i++)
  {
    if (sensors[i])
      count++;
  }

  return count;
}

// Check whether all 16 sensors detect black
bool allSensorsBlack(bool sensors[16])
{
  return countSensors(sensors) == 16;
}

bool isConnected(bool sensors[16])
{
  int c = 0;

  int i = 0;

  while (i < 16 && sensors[i] == 0)
  {
    i++;
    c++;
  }

  int j = 15;

  while (j >= i && sensors[j] == 0)
  {
    j--;
    c++;
  }

  return (((16 - c) == countSensors(sensors)) &&
          (countSensors(sensors) != 0));
}

void copyPattern(bool source[16], bool destination[16])
{
  for (int i = 0; i < 16; i++)
  {
    destination[i] = source[i];
  }
}

// Detect white line surrounded by black
bool isWhiteLine(bool sensors[16])
{
  int i = 0;

  while (i < 16 && sensors[i] == 1)
  {
    i++;
  }

  int j = 15;

  while (j >= 0 && sensors[j] == 1)
  {
    j--;
  }

  // Must have black sensors on both sides
  if (i == 0 || j == 15 || i > j)
    return false;

  // The middle area must contain only zeros
  for (int k = i; k <= j; k++)
  {
    if (sensors[k])
      return false;
  }

  return true;
}

void invertPattern(bool sensors[16])
{
  for (int i = 0; i < 16; i++)
  {
    sensors[i] = !sensors[i];
  }
}

// Make both line colors use the same pattern
void normalizePattern(bool sensors[16])
{
  if (isWhiteLine(sensors))
  {
    invertPattern(sensors);
  }
}

// Stop the robot permanently
void stopRobot()
{
  setMotors(0, 0);
  robotStopped = true;
}

// ================= COLLECTION =================

void collectPattern(bool firstReading[16])
{
  copyPattern(firstReading, currentPattern);

  unsigned long startTime = micros();

  while (micros() - startTime < WINDOW_US)
  {
    bool newReading[16];

    readPattern(newReading);

    // Stop if all sensors detect black
    if (allSensorsBlack(newReading))
    {
      stopRobot();
      return;
    }

    // Normalize every new reading before combining
    normalizePattern(newReading);

    for (int i = 0; i < 16; i++)
    {
      currentPattern[i] =
          currentPattern[i] || newReading[i];
    }
  }
}

// ================= NEW SENSORS =================

bool newLeft = false;
bool newRight = false;

void detectNewSensors()
{
  newLeft = false;
  newRight = false;

  for (int i = 0; i < 16; i++)
  {
    if (currentPattern[i] && !normalPattern[i])
    {
      if (i < 8)
        newLeft = true;
      else
        newRight = true;
    }
  }
}

// ================= MOTOR FUNCTIONS =================

void setMotorA(int speed)
{
  speed = constrain(speed, -255, 255);

  if (speed >= 0)
  {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  }
  else
  {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }

  analogWrite(PWMA, abs(speed));
}

void setMotorB(int speed)
{
  speed = constrain(speed, -255, 255);

  if (speed >= 0)
  {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  }
  else
  {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }

  analogWrite(PWMB, abs(speed));
}

void setMotors(int leftSpeed, int rightSpeed)
{
  setMotorA(leftSpeed);
  setMotorB(rightSpeed);
}

// ================= PID FUNCTIONS =================

float calculateError(bool sensors[16])
{
  float weightedSum = 0;
  int totalSensors = 0;

  for (int i = 0; i < 16; i++)
  {
    if (sensors[i])
    {
      int weight = (i * 1000) - 7500;

      weightedSum += weight;
      totalSensors++;
    }
  }

  return weightedSum / totalSensors;
}

void pdDrive(float error)
{
  float correction =
      KP * error + KD * (error - previousError);

  int leftSpeed = BASE_SPEED + correction;
  int rightSpeed = BASE_SPEED - correction;

  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  setMotors(leftSpeed, rightSpeed);

  previousError = error;
}

// ================= SETUP =================

void setup()
{
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  for (int i = 0; i < 4; i++)
  {
    pinMode(SELECT_PINS[i], OUTPUT);
  }

  pinMode(SENSOR_OUT, INPUT);
  pinMode(START_BTN, INPUT_PULLUP);

  setMotors(0, 0);

  // Wait for start button
  while (digitalRead(START_BTN) == HIGH)
  {
  }

  delay(2000);

  // Wait for a connected line pattern
  bool initialPattern[16];

  do
  {
    readPattern(initialPattern);
    normalizePattern(initialPattern);

  } while (!isConnected(initialPattern));

  copyPattern(initialPattern, normalPattern);

  normalCount = countSensors(normalPattern);

  state = FOLLOW;
}

// ================= MAIN LOOP =================

void loop()
{
  // Keep the robot stopped after black detection
  if (robotStopped)
  {
    setMotors(0, 0);
    return;
  }

  bool reading[16];

  readPattern(reading);

  // Check black before inversion
  if (allSensorsBlack(reading))
  {
    stopRobot();
    return;
  }

  // Normalize the sensor pattern
  normalizePattern(reading);

  // ---------- FOLLOW ----------

  if (state == FOLLOW)
  {
    if (!isConnected(reading))
    {
      state = LOST;
      stateStart = millis();
      return;
    }

    float error = calculateError(reading);

    lastError = error;

    pdDrive(error);

    // Collect readings for 5ms
    collectPattern(reading);

    if (robotStopped)
      return;

    detectNewSensors();

    if (newLeft && newRight)
    {
      state = JUNCTION;

      normalCount = countSensors(normalPattern);

      stateStart = millis();

      setMotors(BASE_SPEED, BASE_SPEED);
    }
    else
    {
      copyPattern(reading, normalPattern);
    }
  }

  // ---------- JUNCTION ----------

  else if (state == JUNCTION)
  {
    setMotors(BASE_SPEED, BASE_SPEED);

    int currentCount = countSensors(reading);

    if (
        millis() - stateStart >= JUNC_MIN_MS &&
        isConnected(reading) &&
        abs(currentCount - normalCount) <= JUNC_COUNT_TOLERANCE)
    {
      copyPattern(reading, normalPattern);

      float error = calculateError(reading);

      lastError = error;
      previousError = error;

      state = FOLLOW;
    }
  }

  // ---------- LOST LINE ----------

  else if (state == LOST)
  {
    if (isConnected(reading))
    {
      copyPattern(reading, normalPattern);

      float error = calculateError(reading);

      lastError = error;
      previousError = error;

      pdDrive(error);

      state = FOLLOW;
    }
    else if (millis() - stateStart < LOST_MAX_MS)
    {
      if (lastError > 0)
      {
        setMotors(SEARCH_SPEED, -SEARCH_SPEED);
      }
      else
      {
        setMotors(-SEARCH_SPEED, SEARCH_SPEED);
      }
    }
    else
    {
      setMotors(0, 0);
    }
  }
}
