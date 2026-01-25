#include <Wire.h>
#include <IBusBM.h>
#include <RPLidar.h>

RPLidar lidar;
IBusBM ibus;

// Motor control and speed pins
const int LeftMotorPin1 = 2;
const int LeftMotorPin2 = 3;
const int RightMotorPin1 = 4;
const int RightMotorPin2 = 5;
const int LeftMotorSpeedPin = 6;
const int RightMotorSpeedPin = 7;

// RPLIDAR motor speed control
const int RPLIDAR_MOTOR = 8;
const int MAX_MOTOR_SPEED = 255;
const float MAX_LIDAR_DISTANCE_CM = 50.0;      // Extended range for better planning
const float MIN_SAFE_DISTANCE_CM = 16.0;       // Emergency stop distance
const float SLOW_DOWN_DISTANCE_CM = 35.0;      // Start slowing down at this distance

// RC channel mappings
enum Channels {
  CH1_LEFT_RIGHT = 0,
  CH2_FORWARD_REVERSE = 1,
  CH3_THROTTLE = 2,
  CH4_RUDDER = 3,
  CH5_AUX1 = 4
};

// ============================================================================
// SMART NAVIGATION SYSTEM - Vector Field Histogram (VFH) Inspired
// ============================================================================

// Sector configuration for 180° front view
const int NUM_SECTORS = 12;                    // 15° per sector (180° / 12)
const float SECTOR_WIDTH = 180.0 / NUM_SECTORS;
const float FRONT_START_ANGLE = 270.0;         // LiDAR 270° = robot's left
const float FRONT_END_ANGLE = 90.0;            // LiDAR 90° = robot's right

// Obstacle density histogram (lower = more open)
float sectorDensity[NUM_SECTORS];
float sectorMinDistance[NUM_SECTORS];          // Closest obstacle per sector
int sectorPointCount[NUM_SECTORS];             // Points detected per sector

// Temporal smoothing - exponential moving average
float smoothedSectorDensity[NUM_SECTORS];
const float SMOOTHING_ALPHA = 0.3;             // 0.0 = full history, 1.0 = no history

// Navigation state
float bestHeading = 0.0;                       // Best direction to travel (-90 to +90)
float steeringCommand = 0.0;                   // Current steering (-1.0 left to +1.0 right)
float speedMultiplier = 1.0;                   // Speed reduction factor (0.0 to 1.0)
bool emergencyStop = false;                    // Critical obstacle detected

// Scan state tracking
bool scanComplete = false;
float lastAngle = 0.0;
unsigned long lastScanTime = 0;
const unsigned long SCAN_TIMEOUT_MS = 500;     // Force process if no new scan

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600);
  ibus.begin(Serial2);
  lidar.begin(Serial1);

  pinMode(LeftMotorPin1, OUTPUT);
  pinMode(LeftMotorPin2, OUTPUT);
  pinMode(RightMotorPin1, OUTPUT);
  pinMode(RightMotorPin2, OUTPUT);
  pinMode(LeftMotorSpeedPin, OUTPUT);
  pinMode(RightMotorSpeedPin, OUTPUT);
  pinMode(RPLIDAR_MOTOR, OUTPUT);

  // Initialize sector arrays
  initializeSectors();
  for (int i = 0; i < NUM_SECTORS; i++) {
    smoothedSectorDensity[i] = 0.0;
  }
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  int rcAux1 = readChannel(CH5_AUX1, 0, 255, 0);
  int rcForwardReverse = readChannel(CH2_FORWARD_REVERSE, -255, 255, 0);
  int rcLeftRight = readChannel(CH1_LEFT_RIGHT, -255, 255, 0);

  controlLidar(rcAux1);

  int leftMotorSpeed, rightMotorSpeed;
  calculateMotorSpeeds(rcAux1, rcForwardReverse, rcLeftRight, leftMotorSpeed, rightMotorSpeed);

  // Apply smart navigation adjustments in autonomous mode
  if (rcAux1 > 10) {
    applySmartNavigation(leftMotorSpeed, rightMotorSpeed);
  }

  controlMotors(leftMotorSpeed, rightMotorSpeed);
}

// ============================================================================
// SECTOR MANAGEMENT
// ============================================================================

void initializeSectors() {
  for (int i = 0; i < NUM_SECTORS; i++) {
    sectorDensity[i] = 0.0;
    sectorMinDistance[i] = MAX_LIDAR_DISTANCE_CM;
    sectorPointCount[i] = 0;
  }
  emergencyStop = false;
}

int angleToSector(float angle) {
  // Convert LiDAR angle to sector index
  // LiDAR: 270° = left, 0° = front, 90° = right
  // Sectors: 0 = far left, NUM_SECTORS-1 = far right

  float normalizedAngle;

  if (angle >= 270.0) {
    // Left side: 270° to 360° maps to 0° to 90° (sectors 0-5)
    normalizedAngle = angle - 270.0;
  } else if (angle <= 90.0) {
    // Right side: 0° to 90° maps to 90° to 180° (sectors 6-11)
    normalizedAngle = angle + 90.0;
  } else {
    // Behind the robot - ignore
    return -1;
  }

  int sector = (int)(normalizedAngle / SECTOR_WIDTH);
  return constrain(sector, 0, NUM_SECTORS - 1);
}

float sectorToAngle(int sector) {
  // Convert sector index back to steering angle (-90 to +90)
  // Sector 0 = -90° (far left), Sector 11 = +90° (far right)
  return (sector - (NUM_SECTORS / 2.0) + 0.5) * SECTOR_WIDTH;
}

// ============================================================================
// LIDAR PROCESSING
// ============================================================================

void controlLidar(int rcAux1) {
  if (rcAux1 < 10) {
    analogWrite(RPLIDAR_MOTOR, 0);
    return;
  }
  analogWrite(RPLIDAR_MOTOR, MAX_MOTOR_SPEED);
  processLidarData();
}

void processLidarData() {
  if (IS_OK(lidar.waitPoint())) {
    float distance = lidar.getCurrentPoint().distance / 10.0; // Convert to cm
    float angle = lidar.getCurrentPoint().angle;
    byte quality = lidar.getCurrentPoint().quality;

    // Detect scan completion (angle wraps around)
    if (angle < lastAngle - 180.0) {
      processScanComplete();
    }
    lastAngle = angle;

    // Add valid points to sector histogram
    if (quality > 0 && distance > 0.0 && distance <= MAX_LIDAR_DISTANCE_CM) {
      addPointToSector(angle, distance);
    }

    lastScanTime = millis();
  } else {
    attemptLidarRecovery();
  }

  // Process if scan takes too long (partial data is better than none)
  if (millis() - lastScanTime > SCAN_TIMEOUT_MS && lastScanTime > 0) {
    processScanComplete();
  }
}

void addPointToSector(float angle, float distance) {
  int sector = angleToSector(angle);
  if (sector < 0) return;  // Behind robot, ignore

  sectorPointCount[sector]++;

  // Track minimum distance in sector
  if (distance < sectorMinDistance[sector]) {
    sectorMinDistance[sector] = distance;
  }

  // Calculate density weight - closer obstacles have exponentially more weight
  // Using inverse square relationship for natural falloff
  float weight = 1.0 / (distance * distance);
  sectorDensity[sector] += weight;

  // Immediate emergency detection for very close frontal obstacles
  if (distance <= MIN_SAFE_DISTANCE_CM) {
    // Check if in frontal sectors (center 4 sectors)
    int centerStart = (NUM_SECTORS / 2) - 2;
    int centerEnd = (NUM_SECTORS / 2) + 2;
    if (sector >= centerStart && sector <= centerEnd) {
      emergencyStop = true;
    }
  }
}

void processScanComplete() {
  // Apply temporal smoothing to reduce jitter
  for (int i = 0; i < NUM_SECTORS; i++) {
    smoothedSectorDensity[i] = SMOOTHING_ALPHA * sectorDensity[i] +
                                (1.0 - SMOOTHING_ALPHA) * smoothedSectorDensity[i];
  }

  // Find best navigation direction
  findBestPath();

  // Reset for next scan
  initializeSectors();
}

// ============================================================================
// SMART PATH FINDING - Vector Field Histogram Algorithm
// ============================================================================

void findBestPath() {
  // Find the sector with lowest obstacle density (most open)
  // Also consider adjacent sectors for wider gaps

  float bestScore = -999999.0;
  int bestSector = NUM_SECTORS / 2;  // Default to straight ahead

  for (int i = 0; i < NUM_SECTORS; i++) {
    float score = calculateSectorScore(i);

    if (score > bestScore) {
      bestScore = score;
      bestSector = i;
    }
  }

  // Convert best sector to steering angle
  bestHeading = sectorToAngle(bestSector);

  // Calculate steering command (-1.0 to +1.0)
  steeringCommand = bestHeading / 90.0;
  steeringCommand = constrain(steeringCommand, -1.0, 1.0);

  // Calculate speed based on obstacle proximity
  calculateSpeedMultiplier();

  // Debug output
  Serial.print("Best sector: ");
  Serial.print(bestSector);
  Serial.print(" Heading: ");
  Serial.print(bestHeading);
  Serial.print("° Steer: ");
  Serial.print(steeringCommand);
  Serial.print(" Speed: ");
  Serial.print(speedMultiplier * 100);
  Serial.println("%");
}

float calculateSectorScore(int sector) {
  // Score = openness - penalties
  // Higher score = better path

  float density = smoothedSectorDensity[sector];
  float minDist = sectorMinDistance[sector];

  // Base score: inverse of density (more open = higher score)
  float openness = 1.0 / (density + 0.001);  // Add small value to avoid division by zero

  // Distance bonus: prefer paths with obstacles further away
  float distanceBonus = minDist / MAX_LIDAR_DISTANCE_CM;

  // Width bonus: prefer wider gaps (check adjacent sectors)
  float widthBonus = 0.0;
  if (sector > 0 && smoothedSectorDensity[sector - 1] < 0.01) widthBonus += 0.5;
  if (sector < NUM_SECTORS - 1 && smoothedSectorDensity[sector + 1] < 0.01) widthBonus += 0.5;

  // Center preference: slight bonus for going straight (less energy, more predictable)
  float centerSector = NUM_SECTORS / 2.0;
  float deviationFromCenter = abs(sector - centerSector) / centerSector;
  float centerBonus = (1.0 - deviationFromCenter) * 0.3;  // Up to 30% bonus for straight

  // Continuity bonus: prefer directions close to current heading (smoother motion)
  float currentSector = (steeringCommand * 90.0 / SECTOR_WIDTH) + (NUM_SECTORS / 2.0);
  float continuityBonus = 1.0 - (abs(sector - currentSector) / NUM_SECTORS);
  continuityBonus *= 0.2;  // Up to 20% bonus for continuity

  // Combined score with weights
  float score = openness * 10.0 +      // Primary: find open space
                distanceBonus * 5.0 +   // Secondary: maximize distance
                widthBonus * 3.0 +      // Tertiary: prefer wide gaps
                centerBonus * 2.0 +     // Slight preference for straight
                continuityBonus * 2.0;  // Smooth path changes

  return score;
}

void calculateSpeedMultiplier() {
  // Find closest obstacle in frontal sectors
  float closestDistance = MAX_LIDAR_DISTANCE_CM;

  int centerStart = (NUM_SECTORS / 2) - 3;
  int centerEnd = (NUM_SECTORS / 2) + 3;

  for (int i = centerStart; i <= centerEnd; i++) {
    if (i >= 0 && i < NUM_SECTORS) {
      if (sectorMinDistance[i] < closestDistance) {
        closestDistance = sectorMinDistance[i];
      }
    }
  }

  // Calculate speed multiplier based on closest obstacle
  if (closestDistance <= MIN_SAFE_DISTANCE_CM) {
    speedMultiplier = 0.0;  // Full stop
    emergencyStop = true;
  } else if (closestDistance <= SLOW_DOWN_DISTANCE_CM) {
    // Linear interpolation between stop and full speed
    speedMultiplier = (closestDistance - MIN_SAFE_DISTANCE_CM) /
                      (SLOW_DOWN_DISTANCE_CM - MIN_SAFE_DISTANCE_CM);
  } else {
    speedMultiplier = 1.0;  // Full speed
  }
}

// ============================================================================
// NAVIGATION APPLICATION
// ============================================================================

void applySmartNavigation(int &leftMotorSpeed, int &rightMotorSpeed) {
  if (emergencyStop) {
    // Emergency: reverse and turn away from obstacle
    Serial.println("EMERGENCY STOP - Reversing!");
    leftMotorSpeed = -MAX_MOTOR_SPEED / 2;
    rightMotorSpeed = -MAX_MOTOR_SPEED / 2;

    // Add slight turn based on last known best direction
    if (steeringCommand < 0) {
      leftMotorSpeed -= 50;  // Turn left while reversing
    } else {
      rightMotorSpeed -= 50;  // Turn right while reversing
    }
    return;
  }

  // Apply speed reduction based on obstacle proximity
  int baseSpeed = (leftMotorSpeed + rightMotorSpeed) / 2;
  baseSpeed = (int)(baseSpeed * speedMultiplier);

  // Apply proportional steering
  // steeringCommand: -1.0 = full left, +1.0 = full right
  float steeringMagnitude = abs(steeringCommand);
  int steeringAdjust = (int)(steeringMagnitude * baseSpeed * 0.8);  // Max 80% differential

  if (steeringCommand < 0) {
    // Turn left: slow down left motor, speed up right
    leftMotorSpeed = baseSpeed - steeringAdjust;
    rightMotorSpeed = baseSpeed + steeringAdjust;
  } else {
    // Turn right: speed up left motor, slow down right
    leftMotorSpeed = baseSpeed + steeringAdjust;
    rightMotorSpeed = baseSpeed - steeringAdjust;
  }

  // Ensure minimum turning ability when steering is commanded
  if (steeringMagnitude > 0.5 && baseSpeed < 50) {
    // Pivot turn when almost stationary but need to turn
    int pivotSpeed = (int)(steeringMagnitude * 100);
    if (steeringCommand < 0) {
      leftMotorSpeed = -pivotSpeed;
      rightMotorSpeed = pivotSpeed;
    } else {
      leftMotorSpeed = pivotSpeed;
      rightMotorSpeed = -pivotSpeed;
    }
  }

  // Constrain to valid range
  leftMotorSpeed = constrain(leftMotorSpeed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  rightMotorSpeed = constrain(rightMotorSpeed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
}

// ============================================================================
// RC INPUT
// ============================================================================

int readChannel(byte channelInput, int minLimit, int maxLimit, int defaultValue) {
  uint16_t ch = ibus.readChannel(channelInput);
  if (ch < 100) return defaultValue;
  return map(ch, 1000, 2000, minLimit, maxLimit);
}

// ============================================================================
// MOTOR SPEED CALCULATION
// ============================================================================

void calculateMotorSpeeds(int rcAux1, int rcForwardReverse, int rcLeftRight, int &leftMotorSpeed, int &rightMotorSpeed) {
  // Use rcAux1 for forward speed in auto mode
  if (rcAux1 > 100) {
    rcForwardReverse = rcAux1;
  }
  leftMotorSpeed = rcForwardReverse + rcLeftRight;
  rightMotorSpeed = rcForwardReverse - rcLeftRight;
}

// ============================================================================
// MOTOR CONTROL
// ============================================================================

void controlMotors(int leftSpeed, int rightSpeed) {
  controlMotor(LeftMotorPin1, LeftMotorPin2, LeftMotorSpeedPin, leftSpeed);
  controlMotor(RightMotorPin1, RightMotorPin2, RightMotorSpeedPin, rightSpeed);
}

void controlMotor(int pin1, int pin2, int speedPin, int speed) {
  digitalWrite(pin1, speed > 0 ? HIGH : LOW);
  digitalWrite(pin2, speed > 0 ? LOW : HIGH);
  analogWrite(speedPin, constrain(abs(speed), 0, 255));
}

// ============================================================================
// LIDAR RECOVERY
// ============================================================================

void attemptLidarRecovery() {
  analogWrite(RPLIDAR_MOTOR, 0);
  Serial.println("Attempting to recover RPLIDAR...");

  rplidar_response_device_info_t info;
  if (IS_OK(lidar.getDeviceInfo(info, 100))) {
    lidar.startScan();
    analogWrite(RPLIDAR_MOTOR, MAX_MOTOR_SPEED);
    delay(1000);
  }
}
