// Motor Driver Connections
#define ENA 6
#define IN1 8
#define IN2 9
#define ENB 5
#define IN3 3
#define IN4 4

// Ultrasonic Sensor Connections
#define TRIG_RIGHT A2
#define ECHO_RIGHT A5
#define TRIG_LEFT 11
#define ECHO_LEFT 10
#define TRIG_FRONT A3
#define ECHO_FRONT A4

// Movement Constants
#define LEFT_BASE_SPEED 160    // Reduced base speed for better control
#define RIGHT_BASE_SPEED 150   // Matched speeds to reduce drift
#define WALL_DISTANCE 25       // Reduced wall distance for better control
#define FRONT_THRESHOLD 30     // Separate threshold for front detection
#define MAX_SPEED 200         // Reduced max speed for better control
#define MIN_SPEED 0

// Motor compensation factor
#define RIGHT_MOTOR_FACTOR 0.95
#define LEFT_MOTOR_FACTOR 1.0  // Removed compensation initially - calibrate based on testing

// Startup control
#define STARTUP_DELAY 1000
#define RAMP_UP_TIME 1500     // Shortened ramp-up time

// Added turn constants
#define TURN_SPEED 130        // Dedicated turning speed
#define TURN_TIME 600         // Fixed turning time in milliseconds

// Added debug interval constant
#define DEBUG_INTERVAL 250    // Print debug info every 250ms

class PIDController {
  private:
    float kp, ki, kd;
    float previousError;
    float integral;
    unsigned long lastTime;
    float output;
    float minOutput;
    float maxOutput;
    float integralLimit;  // Added integral limit to prevent windup

  public:
    PIDController(float p, float i, float d, float minOut, float maxOut) {
      kp = p;
      ki = i;
      kd = d;
      previousError = 0;
      integral = 0;
      lastTime = 0;
      minOutput = minOut;
      maxOutput = maxOut;
      integralLimit = maxOut / 2;  // Set integral limit to half of max output
    }

    float compute(float setpoint, float input) {
      unsigned long currentTime = millis();
      float deltaTime = (currentTime - lastTime) / 1000.0;
      
      if (lastTime == 0) {
        lastTime = currentTime;
        return 0;
      }

      float error = setpoint - input;
      
      // Limit integral windup
      integral = constrain(integral + (error * deltaTime), -integralLimit, integralLimit);
      
      float derivative = (error - previousError) / deltaTime;

      output = (kp * error) + (ki * integral) + (kd * derivative);
      output = constrain(output, minOutput, maxOutput);

      previousError = error;
      lastTime = currentTime;

      return output;
    }

    float getIntegral() { return integral; }
    float getLastError() { return previousError; }

    void reset() {
      previousError = 0;
      integral = 0;
      lastTime = 0;
    }
};

// Adjusted PID values for smoother control
PIDController wallPID(1.5, 0.05, 0.8, -100, 100);  // Reduced output range for gentler corrections

// Global variables
unsigned long startTime = 0;
unsigned long lastDebugTime = 0;  // Added for debug timing
bool isStartupComplete = false;
int preferredWallSide = -1;  // -1: undecided, 0: left, 1: right

// Function to set up motor pins
void setupMotors() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
}

// Added debouncing for ultrasonic sensors
int readUltrasonicDistance(int trigPin, int echoPin) {
  const int READINGS = 3;  // Number of readings to average
  int total = 0;
  
  for(int i = 0; i < READINGS; i++) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    long duration = pulseIn(echoPin, HIGH, 23529);  // Added timeout (4m range)
    if (duration == 0) return 400;  // Return max range if timeout
    
    int distance = duration * 0.034 / 2;
    total += constrain(distance, 0, 400);  // Limit maximum reading
    delay(10);  // Short delay between readings
  }
  
  return total / READINGS;
}

// Improved turning function
void turnRobot(bool turnLeft) {
  stopMotors();
  delay(100);  // Brief pause before turning
  
  if (turnLeft) {
    Serial.println("Turning LEFT");
    setMotorSpeeds(-TURN_SPEED, TURN_SPEED);
  } else {
    Serial.println("Turning RIGHT");
    setMotorSpeeds(TURN_SPEED, -TURN_SPEED);
  }
  
  delay(TURN_TIME);  // Fixed turn time
  stopMotors();
  delay(100);  // Brief pause after turning
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // Apply motor compensation factors
  leftSpeed = leftSpeed * LEFT_MOTOR_FACTOR;
  rightSpeed = rightSpeed * RIGHT_MOTOR_FACTOR;
  
  // Constrain speeds
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);
  
  // Set left motor
  analogWrite(ENA, abs(leftSpeed));
  digitalWrite(IN1, leftSpeed >= 0 ? LOW : HIGH);
  digitalWrite(IN2, leftSpeed >= 0 ? HIGH : LOW);

  // Set right motor
  analogWrite(ENB, abs(rightSpeed));
  digitalWrite(IN3, rightSpeed >= 0 ? LOW : HIGH);
  digitalWrite(IN4, rightSpeed >= 0 ? HIGH : LOW);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void printDebugInfo(int frontDist, int leftDist, int rightDist, float pidOutput, int leftSpeed, int rightSpeed) {
  unsigned long currentTime = millis();
  if (currentTime - lastDebugTime >= DEBUG_INTERVAL) {
    Serial.println("\n--- Sensor Readings ---");
    Serial.print("Front: "); Serial.print(frontDist); Serial.println(" cm");
    Serial.print("Left:  "); Serial.print(leftDist); Serial.println(" cm");
    Serial.print("Right: "); Serial.print(rightDist); Serial.println(" cm");
    
    Serial.println("\n--- Control Info ---");
    Serial.print("Wall Side: "); 
    Serial.println(preferredWallSide == -1 ? "Undecided" : 
                  preferredWallSide == 0 ? "Left" : "Right");
    Serial.print("PID Output: "); Serial.println(pidOutput);
    Serial.print("PID Error: "); Serial.println(wallPID.getLastError());
    Serial.print("PID Integral: "); Serial.println(wallPID.getIntegral());
    
    Serial.println("\n--- Motor Speeds ---");
    Serial.print("Left:  "); Serial.println(leftSpeed);
    Serial.print("Right: "); Serial.println(rightSpeed);
    Serial.println("-------------------\n");
    
    lastDebugTime = currentTime;
  }
}

void setup() {
  Serial.begin(9600);
  Serial.println("Wall Following Robot Starting...");
  
  setupMotors();

  pinMode(TRIG_RIGHT, OUTPUT);
  pinMode(ECHO_RIGHT, INPUT);
  pinMode(TRIG_LEFT, OUTPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_FRONT, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);

  startTime = millis();
  stopMotors();
  delay(STARTUP_DELAY);
  Serial.println("Setup Complete!");
}

void loop() {
  int frontDist = readUltrasonicDistance(TRIG_FRONT, ECHO_FRONT);
  int leftDist = readUltrasonicDistance(TRIG_LEFT, ECHO_LEFT);
  int rightDist = readUltrasonicDistance(TRIG_RIGHT, ECHO_RIGHT);

  // Decide which wall to follow if not yet decided
  if (preferredWallSide == -1) {
    if (leftDist < rightDist && leftDist < 50) {
      preferredWallSide = 0;  // Follow left wall
      Serial.println("Selected LEFT wall to follow");
    } else if (rightDist < 50) {
      preferredWallSide = 1;  // Follow right wall
      Serial.println("Selected RIGHT wall to follow");
    }
  }

  // Handle front obstacle with fixed logic
  if (frontDist < FRONT_THRESHOLD) {
    Serial.println("Front obstacle detected!");
    
    if (preferredWallSide == 1) {  // If following right wall
      if (rightDist > leftDist) {
        Serial.println("Right distance greater than left - turning RIGHT");
        turnRobot(false);  // Turn right
      } else {
        Serial.println("Right distance less than left - turning LEFT");
        turnRobot(true);   // Turn left
      }
    } else {  // If following left wall
      if (leftDist > rightDist) {
        Serial.println("Left distance greater than right - turning LEFT");
        turnRobot(true);   // Turn left
      } else {
        Serial.println("Left distance less than right - turning RIGHT");
        turnRobot(false);  // Turn right
      }
    }
    
    wallPID.reset();
    return;
  }

  // Wall following logic
  float pidInput, pidOutput;
  int leftSpeed, rightSpeed;
  
  if (preferredWallSide == 0) {  // Following left wall
    pidInput = leftDist;
    pidOutput = wallPID.compute(WALL_DISTANCE, pidInput);
    
    // Convert PID output to motor speeds
    leftSpeed = LEFT_BASE_SPEED - pidOutput;
    rightSpeed = RIGHT_BASE_SPEED + pidOutput;
  } else if (preferredWallSide == 1) {  // Following right wall
    pidInput = rightDist;
    pidOutput = wallPID.compute(WALL_DISTANCE, pidInput);
    
    // Convert PID output to motor speeds (note the reversed signs)
    leftSpeed = LEFT_BASE_SPEED + pidOutput;
    rightSpeed = RIGHT_BASE_SPEED - pidOutput;
  } else {  // No wall selected yet, move forward
    leftSpeed = LEFT_BASE_SPEED;
    rightSpeed = RIGHT_BASE_SPEED;
  }
  
  // Set the motor speeds
  setMotorSpeeds(leftSpeed, rightSpeed);
  
  // Print debug information
  printDebugInfo(frontDist, leftDist, rightDist, pidOutput, leftSpeed, rightSpeed);
}