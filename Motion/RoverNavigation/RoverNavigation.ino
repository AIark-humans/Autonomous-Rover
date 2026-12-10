
#include <Servo.h>
#include <string.h>

// Ultrasonic sensor
const int trigPin = 6;
const int echoPin = 5;

// Servo
const int servoPin = 3;
Servo lookServo;

const byte leftForwardPin = 9;
const byte leftReversePin = 8;
const byte rightForwardPin = 11;
const byte rightReversePin = 12;

// Configuration
const float toleratedDistance = 150.0; // cm
const int firstAngle = 30;
const int lastAngle = 150;
const int angleStep = 15;
const int maxMoveCm = 25;
const int stopGapCm = 15;
const unsigned long stepMs = 530;
const unsigned long quarterTurnMs = 1200;
const float halfWidthCells = 2.0f;
const float halfCellDiagonal = 0.71f;

// Distance Map
const int gridSize = 30;
const int sensorColumn = gridSize / 2;
byte distanceMap[gridSize][gridSize] = {};
const byte cell_size = 5; // cm

struct Move {
  int8_t turnDegrees;
  byte steps;
};

float checkArea() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Echo pulse duration in microseconds
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);

  if (duration == 0) {
    return -1.0;
  }

  // Calculate distance in cm
  return duration * 0.0343 / 2.0;
}

// Update an individual cell
void updateCell(int x, int y, bool occupied) {
  byte cell = distanceMap[x][y];

  bool oldOccupied = cell / 100;
  bool observed = (cell / 10) % 10;
  byte count = cell % 10;

  // First observation
  if (!observed) {
    oldOccupied = occupied;
    observed = true;
    count = 0;
  }

  // Measurement agrees with previous measurements
  else if (oldOccupied == occupied) {
    if (count < 9) {
      count++;
    }
  }

  // Measurement contradicts previous measurements
  else {
    if (count > 0) {
      count--;
    }
    else {
      oldOccupied = occupied;
    }
  }

  distanceMap[x][y] = oldOccupied * 100 + observed * 10 + count;
}

// Update all cells affected by the measurement
void updateDistanceMap(float angle, float distance) {
  if (distance < 0) {
    return;
  }

  float minAngle = angle - 7.5;
  float maxAngle = angle + 7.5;

  bool hit = distance <= toleratedDistance;

  if (!hit) {
    distance = toleratedDistance;
  }

  for (int i = 0; i < gridSize; i++) {
    for (int j = 0; j < gridSize; j++) {

      // Coordinates relative to sensor
      float x = (i - sensorColumn) * cell_size;
      float y = j * cell_size;

      if (x == 0 && y == 0) {
        continue;
      }

      // Distance from sensor
      float r = sqrt(x*x + y*y);

      if (r > distance + (hit ? cell_size/2.0 : 0)) {
        continue;
      }

      // Angle relative to sensor
      float theta = degrees(atan2(y, x));

      if (theta >= minAngle && theta <= maxAngle) {

        // Occupied cells
        if (hit && r >= distance - cell_size/2.0) {
          updateCell(i, j, true);
        }

        // Unoccupied cells
        else {
          updateCell(i, j, false);
        }
      }
    }
  }
}

// Transmit the entire map
void printDistanceMap() {
  Serial.println("MAP_START");

  for (int y = 0; y < gridSize; y++) {
    for (int x = 0; x < gridSize; x++) {
      Serial.print(distanceMap[x][y]);

      if (x < gridSize - 1) {
        Serial.print(",");
      }
    }

    Serial.println();
  }

  Serial.println("MAP_END");
}

// Scan an angle and update the map
void scanAngle(int pos) {
  lookServo.write(pos);
  delay(pos == firstAngle ? 300 : 60);

  float result = checkArea();
  updateDistanceMap(pos, result);
}

static byte clearRun(int turnDegrees) {
  const float forwardX = sin(radians(turnDegrees));
  const float forwardY = cos(radians(turnDegrees));
  float limit = gridSize - 1;

  for (int x = 0; x < gridSize; ++x) {
    const float dx = x - sensorColumn;
    for (int y = 1; y < gridSize; ++y) {
      if (distanceMap[x][y] < 110) {
        continue;
      }
      const float ahead = dx * forwardX + y * forwardY;
      const float across = dx * forwardY - y * forwardX;
      if (ahead > 0 && fabs(across) <= halfWidthCells + halfCellDiagonal) {
        limit = min(limit, ahead - halfCellDiagonal);
      }
    }
  }

  byte steps = 0;
  for (byte step = 1; step <= limit; ++step) {
    const int x = sensorColumn + int(roundf(step * forwardX));
    const int y = int(roundf(step * forwardY));
    if (x < 0 || x >= gridSize || y < 0 || y >= gridSize) {
      break;
    }
    const byte cell = distanceMap[x][y];
    if (cell < 10 || cell > 19) {
      break;
    }
    steps = step;
  }
  return steps;
}

static Move pickMove() {
  byte bestRun = 0;
  int bestTurn = 0;
  for (int angle = firstAngle + angleStep; angle < lastAngle; angle += angleStep) {
    const int turn = 90 - angle;
    const byte run = clearRun(turn);
    if (run > bestRun || (run == bestRun && abs(turn) < abs(bestTurn))) {
      bestRun = run;
      bestTurn = turn;
    }
  }

  const int driveCm = constrain(bestRun * cell_size - stopGapCm, 0, maxMoveCm);
  return {int8_t(bestTurn), byte(driveCm / cell_size)};
}

static void setDrive(int8_t left, int8_t right) {
  digitalWrite(leftForwardPin, left >= 0 ? HIGH : LOW);
  digitalWrite(leftReversePin, left <= 0 ? HIGH : LOW);
  digitalWrite(rightForwardPin, right >= 0 ? HIGH : LOW);
  digitalWrite(rightReversePin, right <= 0 ? HIGH : LOW);
}

static void moveFor(int8_t left, int8_t right, unsigned long durationMs) {
  setDrive(left, right);
  delay(durationMs);
  setDrive(0, 0);
  delay(150);
}

void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(leftForwardPin, OUTPUT);
  pinMode(leftReversePin, OUTPUT);
  pinMode(rightForwardPin, OUTPUT);
  pinMode(rightReversePin, OUTPUT);
  setDrive(0, 0);

  lookServo.attach(servoPin);

  Serial.begin(115200);
}

void loop() {
  memset(distanceMap, 0, sizeof(distanceMap));
  // Forward sweep
  for (int pos = firstAngle; pos <= lastAngle; pos += angleStep) {
    scanAngle(pos);
  }
  printDistanceMap();

  const Move move = pickMove();
  if (move.steps == 0) {
    return;
  }

  if (move.turnDegrees != 0) {
    const int8_t direction = move.turnDegrees > 0 ? 1 : -1;
    moveFor(direction, -direction, quarterTurnMs * abs(move.turnDegrees) / 90);
  }
  moveFor(1, 1, move.steps * stepMs);
}
