#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Arduino_BMI270_BMM150.h>
#include <SparkFun_TB6612.h>

// OLED
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Motors
#define AIN1 6
#define AIN2 7
#define PWMA 8
#define BIN1 3
#define BIN2 4
#define PWMB 2
#define STBY 5
#define StartButton A7

// Encoders
#define LEFT_ENC_A A1
#define LEFT_ENC_B A0
#define RIGHT_ENC_A 11
#define RIGHT_ENC_B 12

Motor motorA = Motor(AIN1, AIN2, PWMA, 1, STBY); // left
Motor motorB = Motor(BIN1, BIN2, PWMB, 1, STBY); // right


int accelTicks = 1500;
int acc_minSpeed = 40;
int dec_minSpeed = 30;
int maxSpeed = 250;
int acceleration = 200;

// Distances and angles
float ppr = 358.32;
float wheelCircum = 27.25;
float canDist = 469.6;
float turnAngle = 11.93;
int endDist_adj= 0;
float endTurn_adj= 0;

//PIDs
float Kp = 3.0;
float Ki = 1.0;
float Kd = 0.5;

// Tick variables
volatile long leftTicks = 0;
volatile long rightTicks = 0;
long lastLTicks = 0;
long lastRTicks = 0;

// Gyro PID variables
float yaw = 0;
float targetYaw = 0;
float lastError = 0;
float integral = 0;

// Gyro calibration variables
float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;
bool gyroCalibrated = false;   // NOTE: lines 66-68 were not in the screenshots; declaration restored so it compiles
unsigned long lastTime = 0;

// Encoder interrupts
void leftEncoderISR() {
  if (digitalRead(LEFT_ENC_A) == digitalRead(LEFT_ENC_B)) leftTicks++;
  else leftTicks--;
}

void rightEncoderISR() {
  if (digitalRead(RIGHT_ENC_A) == digitalRead(RIGHT_ENC_B)) rightTicks--;
  else rightTicks++;
}


void setMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  motorA.drive(left);
  motorB.drive(right);
}


void calibrateGyro() {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.print("Calibrating Gyro");
  display.setCursor(0, 10);
  display.print("Keep robot still!");
  display.display();

  Serial.println("Starting gyro calibration...");
  Serial.println("Keep robot completely still for 5 seconds!");


  gyroBiasX = 0;
  gyroBiasY = 0;
  gyroBiasZ = 0;

  const int numSamples = 1000;
  float sumX = 0, sumY = 0, sumZ = 0;


  delay(1000);

  for (int i = 0; i < numSamples; i++) {
    float gx, gy, gz;

    if (IMU.readGyroscope(gx, gy, gz)) {
      sumX += gx;
      sumY += gy;
      sumZ += gz;
    }


    if (i % 100 == 0) {
      display.clearDisplay();
      display.setCursor(0, 0);
      display.print("Calibrating...");
      display.setCursor(0, 10);
      display.print("Progress: ");
      display.print((i * 100) / numSamples);
      display.print("%");
      display.setCursor(0, 20);
      display.print("Sample: ");
      display.print(i);          // NOTE: lines 133-139 were cut off in the screenshots; restored
      display.display();
    }

    delay(5);
  }


  gyroBiasX = sumX / numSamples;
  gyroBiasY = sumY / numSamples;
  gyroBiasZ = sumZ / numSamples;

  gyroCalibrated = true;


  display.clearDisplay();
  display.setCursor(0, 0);
  display.print("Calibration Done!");
  display.setCursor(0, 10);
  display.print("Bias X: ");
  display.print(gyroBiasX, 3);
  display.setCursor(0, 20);
  display.print("Bias Y: ");
  display.print(gyroBiasY, 3);
  display.setCursor(0, 30);
  display.print("Bias Z: ");
  display.print(gyroBiasZ, 3);
  display.setCursor(0, 50);
  display.print("Press button to start");
  display.display();

  Serial.println("Gyro calibration complete!");
  Serial.print("Bias X: "); Serial.println(gyroBiasX, 6);
  Serial.print("Bias Y: "); Serial.println(gyroBiasY, 6);
  Serial.print("Bias Z: "); Serial.println(gyroBiasZ, 6);

  delay(1000);
}


void updateYaw() {
  if (!gyroCalibrated) return;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  if (dt > 0.001 && dt < 0.1) {
    float gx, gy, gz;

    if (IMU.readGyroscope(gx, gy, gz)) {
      gz = gz - gyroBiasZ;


      if (abs(gz) < 0.1) {
        gz = 0;
      }

      yaw -= gz * dt;
    }
  }
}

void resetYaw() {
  yaw = 0;
  integral = 0;
  lastError = 0;
  Serial.println("Yaw reset to 0");
}


float calculatePID() {
  unsigned long now = millis();
  static unsigned long lastPIDTime = 0;
  float dt = (now - lastPIDTime) / 1000.0;
  lastPIDTime = now;

  if (dt < 0.01) return Kp * (targetYaw - yaw);

  float error = targetYaw - yaw;
  integral += error * dt;
  integral = constrain(integral, -50, 50);
  float derivative = (error - lastError) / dt;
  lastError = error;

  return Kp * error + Ki * integral + Kd * derivative;
}

int calculateTrapezoidSpeed(long currentTicks, long targetTicks, unsigned long deltaTime, bool reset = false) {
  static int currentSpeed = 0;
  static unsigned long lastSpeedTime = 0;

  if (reset) {
    currentSpeed = 0;
    lastSpeedTime = deltaTime;
    return 0;
  }

  float dt = (deltaTime - lastSpeedTime) / 1000.0;
  lastSpeedTime = deltaTime;

  if (dt < 0.005) return currentSpeed;

  long remainingTicks = targetTicks - currentTicks;

  int targetSpeed;

  if (currentTicks < accelTicks) {

    targetSpeed = acc_minSpeed + ((maxSpeed - acc_minSpeed) * currentTicks) / accelTicks;
  } else if (remainingTicks > accelTicks) {

    targetSpeed = maxSpeed;
  } else {

    targetSpeed = dec_minSpeed + ((maxSpeed - dec_minSpeed) * remainingTicks) / accelTicks;
  }
    currentSpeed = targetSpeed;

  if (remainingTicks > 10 && currentSpeed < dec_minSpeed) {
    currentSpeed = dec_minSpeed;
  }
  return currentSpeed;
}

void driveStraight(int ticks, float tYaw) {
  targetYaw = tYaw;
  leftTicks = 0;
  rightTicks = 0;
  lastLTicks = 0;
  lastRTicks = 0;
  integral = 0;
  lastError = 0;


  calculateTrapezoidSpeed(0, ticks, millis(), true);

  unsigned long startTime = millis();

  while ((leftTicks + rightTicks) / 2 < ticks) {
    updateYaw();

    long currentTicks = (leftTicks + rightTicks) / 2;
    unsigned long now = millis();


    int baseSpeed = calculateTrapezoidSpeed(currentTicks, ticks, now);

    float correction = calculatePID();

    int leftSpeed = baseSpeed + correction;
    int rightSpeed = baseSpeed - correction;
    setMotors(leftSpeed, rightSpeed);

    lastLTicks = leftTicks;
    lastRTicks = rightTicks;

    delay(20);
  }
  setMotors(0,0);
  delay(50);
}

void turn(float targetYawAngle) {
  integral = 0;
  lastError = 0;

  unsigned long startTime = millis();
  int turnSpeed = 70;

  while ((targetYawAngle - yaw) > 0.1) {
    updateYaw();

    if (targetYawAngle - yaw > 0) {
      setMotors(turnSpeed, -turnSpeed);
    } else {
      // setMotors(0, turnSpeed);
    }


    delay(20);
  }
  setMotors(0,0);
  delay(200);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();


  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (1);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  pinMode(StartButton, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), rightEncoderISR, CHANGE);

  if (!IMU.begin()) {
    display.clearDisplay();
    display.print("IMU Failed!");
    display.display();
    while (1);
  }

  delay(1000);
  calibrateGyro();


  display.clearDisplay();
  display.print("Calibrated!");
  display.setCursor(0, 10);
  display.print("Press button");
  display.setCursor(0, 20);
  display.print("to start");
  display.display();

  lastTime = millis();
}

void cans(int ticks, float tYaw) {
  targetYaw = tYaw;
  leftTicks = 0;
  rightTicks = 0;
  lastLTicks = 0;
  lastRTicks = 0;
  integral = 0;
  lastError = 0;

  calculateTrapezoidSpeed(0, ticks, millis(), true);

  unsigned long startTime = millis();

  while ((leftTicks + rightTicks) / 2 < ticks) {
    updateYaw();

    long currentTicks = (leftTicks + rightTicks) / 2;
    unsigned long now = millis();

    int baseSpeed = 80;

    float correction = calculatePID();

    int leftSpeed = baseSpeed + correction;
    int rightSpeed = baseSpeed - correction;
    setMotors(leftSpeed, rightSpeed);

    lastLTicks = leftTicks;
    lastRTicks = rightTicks;

    delay(20);
  }
  setMotors(0,0);
  delay(50);
}


void loop() {
  static bool started = false;
    updateYaw();

    display.clearDisplay();
    display.setCursor(0, 0);
    display.print("Ticks: ");
    display.print(leftTicks);
    display.print("/");
    display.print(rightTicks);
    display.setCursor(0, 20);
    display.print("Yaw: ");
    display.print(yaw, 4);
    display.print(" -> ");
    display.print(targetYaw, 1);

    display.display();

  if (digitalRead(StartButton) == LOW && !started) {
    started = true;
    delay(200);

    resetYaw();

    driveStraight(round(canDist/wheelCircum)*ppr, 0);
    delay(50);
    turn(turnAngle);
    delay(50);
    cans(930, turnAngle);
    delay(50);
    turn(turnAngle*2 + endTurn_adj);
    driveStraight(round(canDist/wheelCircum)*ppr + round(endDist_adj/wheelCircum)*ppr, turnAngle*2 + endTurn_adj);
    setMotors(0, 0);
    delay(300);
    started = false;
  }
}
