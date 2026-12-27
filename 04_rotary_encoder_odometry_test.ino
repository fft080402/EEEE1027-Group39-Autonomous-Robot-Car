#include <Wire.h>
#include <LiquidCrystal.h>
#include <math.h>

// =================================================
// 1. LCD Shield
// =================================================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =================================================
// 2. L298N 电机引脚
// =================================================
// 右电机
const int ENA = 11;
const int IN1 = A1;
const int IN2 = A2;

// 左电机
const int ENB = 3;
const int IN3 = A3;
const int IN4 = 2;

// =================================================
// 3. MPU6050
// SDA = A4
// SCL = A5
// =================================================
const byte MPU_ADDR = 0x68;

float gyroXOffset = 0;
float gyroZOffset = 0;

float pitchDeg = 0;
float correctedPitch = 0;
float gyroZRate = 0;

unsigned long lastMPUTime = 0;

// =================================================
// 4. 坡度补偿
// 原始坡度38.2°，实际约30°
// =================================================
const float PITCH_CORRECTION = 8.2;

// =================================================
// 5. 速度设置
// =================================================
const int BASE_SPEED = 100;
const int RAMP_SPEED = 220;
const int TURN_SPEED = 180;
const int SLOW_TURN_SPEED = 80;

int currentSpeed = BASE_SPEED;

// =================================================
// 6. 坡道检测参数
// =================================================
const float RAMP_ENTER_ANGLE = 8.0;
const float RAMP_EXIT_ANGLE = 4.0;

const unsigned long RAMP_STABLE_TIME = 100;
const unsigned long LEVEL_STABLE_TIME = 500;

const unsigned long RAMP_STOP_TIME = 4000;

// =================================================
// 7. 最大坡度
// =================================================
float maxRampAngle = 0;

// =================================================
// 8. 360度旋转
// =================================================
float rotationAngle = 0;

unsigned long lastRotationTime = 0;

const float ROTATION_TARGET = 360.0;

// =================================================
// 9. 状态机
// =================================================
enum RobotState {
  STRAIGHT,
  CROSS_RAMP,
  RAMP_STOP,
  ROTATE_360,
  FINISHED
};

RobotState state = STRAIGHT;

unsigned long stateStartTime = 0;

// =================================================
// 10. 坡道检测计时
// =================================================
unsigned long rampAngleStart = 0;
unsigned long levelAngleStart = 0;

// =================================================
// 11. MPU6050读取
// =================================================
void readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 14, true);

  if (Wire.available() < 14) {
    return;
  }

  int16_t axRaw = Wire.read() << 8 | Wire.read();
  int16_t ayRaw = Wire.read() << 8 | Wire.read();
  int16_t azRaw = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  int16_t gxRaw = Wire.read() << 8 | Wire.read();
  int16_t gyRaw = Wire.read() << 8 | Wire.read();
  int16_t gzRaw = Wire.read() << 8 | Wire.read();

  float ay = ayRaw / 16384.0;
  float az = azRaw / 16384.0;

  float accelPitch = atan2(ay, az) * 180.0 / PI;

  float gyroX = gxRaw / 131.0 - gyroXOffset;

  gyroZRate = gzRaw / 131.0 - gyroZOffset;

  unsigned long now = micros();

  float dt = 0;

  if (lastMPUTime != 0) {
    dt = (now - lastMPUTime) / 1000000.0;
  }

  lastMPUTime = now;

  if (dt > 0 && dt < 0.1) {

    pitchDeg = 0.98 * (pitchDeg + gyroX * dt)
             + 0.02 * accelPitch;

  } else {

    pitchDeg = accelPitch;
  }

  // -----------------------------------------------
  // 坡度补偿
  // 平地0°保持0°
  // 正角度减去8.2°
  // 负角度加上8.2°
  // -----------------------------------------------
  if (pitchDeg > 0) {

    correctedPitch = pitchDeg - PITCH_CORRECTION;

    if (correctedPitch < 0) {
      correctedPitch = 0;
    }

  } else if (pitchDeg < 0) {

    correctedPitch = pitchDeg + PITCH_CORRECTION;

    if (correctedPitch > 0) {
      correctedPitch = 0;
    }

  } else {

    correctedPitch = 0;
  }
}

// =================================================
// 12. MPU6050校准
// 开机时保持小车静止
// =================================================
void calibrateMPU() {

  long gxSum = 0;
  long gzSum = 0;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("MPU Calibration");

  for (int i = 0; i < 1000; i++) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 6, true);

    if (Wire.available() >= 6) {

      int16_t gx = Wire.read() << 8 | Wire.read();
      int16_t gy = Wire.read() << 8 | Wire.read();
      int16_t gz = Wire.read() << 8 | Wire.read();

      gxSum += gx;
      gzSum += gz;
    }

    delay(2);
  }

  gyroXOffset = (gxSum / 1000.0) / 131.0;
  gyroZOffset = (gzSum / 1000.0) / 131.0;

  pitchDeg = 0;
  correctedPitch = 0;

  lastMPUTime = micros();
}

// =================================================
// 13. 电机控制
// =================================================
void setOneMotor(int speed, int en, int inA, int inB) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {

    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);

  } else if (speed < 0) {

    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);

  } else {

    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }

  analogWrite(en, abs(speed));
}

void setMotors(int leftSpeed, int rightSpeed) {

  setOneMotor(leftSpeed, ENB, IN3, IN4);
  setOneMotor(rightSpeed, ENA, IN1, IN2);
}

void stopMotors() {

  setMotors(0, 0);
}

// =================================================
// 14. 开始360度旋转
// =================================================
void startRotation() {

  rotationAngle = 0;

  lastRotationTime = micros();

  state = ROTATE_360;
  stateStartTime = millis();
}

// =================================================
// 15. 原地旋转360度
// =================================================
void rotate360() {

  unsigned long now = micros();

  float dt = (now - lastRotationTime) / 1000000.0;

  lastRotationTime = now;

  if (dt > 0 && dt < 0.1) {

    rotationAngle += abs(gyroZRate) * dt;
  }

  // 达到360度
  if (rotationAngle >= ROTATION_TARGET) {

    stopMotors();

    state = FINISHED;
    stateStartTime = millis();

    return;
  }

  int speed = TURN_SPEED;

  // 接近360度减速
  if (rotationAngle >= 330.0) {

    speed = SLOW_TURN_SPEED;
  }

  // 顺时针原地旋转
  setMotors(speed, -speed);

  // 15秒超时保护
  if (millis() - stateStartTime > 15000) {

    stopMotors();

    state = FINISHED;
  }
}

// =================================================
// 16. LCD显示
// =================================================
void updateLCD() {

  static unsigned long lastLCDTime = 0;

  if (millis() - lastLCDTime < 200) {
    return;
  }

  lastLCDTime = millis();

  lcd.setCursor(0, 0);

  switch (state) {

    case STRAIGHT:
      lcd.print("Straight        ");
      break;

    case CROSS_RAMP:
      lcd.print("Crossing Ramp   ");
      break;

    case RAMP_STOP:
      lcd.print("Ramp Stop 4s    ");
      break;

    case ROTATE_360:
      lcd.print("Rotate 360      ");
      break;

    case FINISHED:

      lcd.print("TASK FINISHED   ");

      lcd.setCursor(0, 1);

      lcd.print("MAX PITCH:");
      lcd.print(maxRampAngle, 1);
      lcd.print((char)223);
      lcd.print(" ");

      return;
  }

  lcd.setCursor(0, 1);

  if (state == ROTATE_360) {

    lcd.print("Angle:");
    lcd.print(rotationAngle, 0);
    lcd.print(" deg   ");

  } else {

    lcd.print("Pitch:");
    lcd.print(correctedPitch, 1);
    lcd.print((char)223);
    lcd.print("       ");
  }
}

// =================================================
// 17. 初始化
// =================================================
void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  lcd.begin(16, 2);
  lcd.clear();

  Wire.begin();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  delay(500);

  calibrateMPU();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Group 39 Ready");

  delay(1000);

  maxRampAngle = 0;

  state = STRAIGHT;
  stateStartTime = millis();
}

// =================================================
// 18. 主程序
// =================================================
void loop() {

  readMPU();

  // 记录坡道阶段的最大修正坡度
  if (state == CROSS_RAMP) {

    float actualPitch = abs(correctedPitch);

    if (actualPitch > maxRampAngle) {

      maxRampAngle = actualPitch;
    }
  }

  updateLCD();

  switch (state) {

    // ---------------------------------------------
    // 第一阶段：直行
    // ---------------------------------------------
    case STRAIGHT: {

      currentSpeed = BASE_SPEED;

      setMotors(currentSpeed, currentSpeed);

      if (correctedPitch >= RAMP_ENTER_ANGLE) {

        if (rampAngleStart == 0) {

          rampAngleStart = millis();
        }

        if (millis() - rampAngleStart >= RAMP_STABLE_TIME) {

          state = CROSS_RAMP;
          stateStartTime = millis();

          levelAngleStart = 0;
        }

      } else {

        rampAngleStart = 0;
      }

      break;
    }

    // ---------------------------------------------
    // 第二阶段：上坡加速
    // ---------------------------------------------
    case CROSS_RAMP: {

      currentSpeed = RAMP_SPEED;

      setMotors(RAMP_SPEED, RAMP_SPEED);

      // 检测坡顶水平位置
      if (correctedPitch <= RAMP_EXIT_ANGLE) {

        if (levelAngleStart == 0) {

          levelAngleStart = millis();
        }

        if (millis() - levelAngleStart >= LEVEL_STABLE_TIME) {

          stopMotors();

          state = RAMP_STOP;
          stateStartTime = millis();

          levelAngleStart = 0;
        }

      } else {

        levelAngleStart = 0;
      }

      break;
    }

    // ---------------------------------------------
    // 第三阶段：坡顶停车4秒
    // ---------------------------------------------
    case RAMP_STOP: {

      stopMotors();

      if (millis() - stateStartTime >= RAMP_STOP_TIME) {

        startRotation();
      }

      break;
    }

    // ---------------------------------------------
    // 第四阶段：原地旋转360度
    // ---------------------------------------------
    case ROTATE_360: {

      rotate360();

      break;
    }

    // ---------------------------------------------
    // 第五阶段：完成
    // ---------------------------------------------
    case FINISHED: {

      stopMotors();

      break;
    }
  }
}