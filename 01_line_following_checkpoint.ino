#include <LiquidCrystal.h>

// =====================================
// 1. LCD Shield
// =====================================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// 2. L298N 电机引脚
// =====================================

// 右电机
const int ENA = 11;
const int IN1 = A1;
const int IN2 = A2;

// 左电机
const int ENB = 3;
const int IN3 = A3;
const int IN4 = 2;

// =====================================
// 3. SR04 超声波传感器
// =====================================
const int TRIG_PIN = A4;
const int ECHO_PIN = A5;

// =====================================
// 4. 参数
// =====================================
const int MOTOR_SPEED = 100;
const float STOP_DISTANCE = 10.0;

unsigned long lastLCDUpdate = 0;

float distanceCM = 0;
bool sensorValid = false;

// =====================================
// 5. 电机控制
// =====================================
void moveForward() {
  // 右电机正转
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // 左电机正转
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================
// 6. 测量距离
// =====================================
float readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 25000UL);

  // 没有收到回波，视为测量无效
  if (duration == 0) {
    sensorValid = false;
    return -1;
  }

  sensorValid = true;

  float distance = duration * 0.0343 / 2.0;

  return distance;
}

// =====================================
// 7. LCD 显示
// =====================================
void displayStatus(bool stopped) {
  if (millis() - lastLCDUpdate < 250) {
    return;
  }

  lastLCDUpdate = millis();

  lcd.setCursor(0, 0);
  lcd.print("Distance:       ");

  lcd.setCursor(10, 0);

  if (!sensorValid) {
    lcd.print("ERR");
  } else {
    lcd.print(distanceCM, 1);
  }

  lcd.setCursor(0, 1);

  if (!sensorValid) {
    lcd.print("Sensor Error    ");
  } else if (stopped) {
    lcd.print("STOP: TOO CLOSE ");
  } else {
    lcd.print("Moving Forward  ");
  }
}

// =====================================
// 8. Setup
// =====================================
void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  lcd.begin(16, 2);

  stopMotors();

  lcd.setCursor(0, 0);
  lcd.print("SR04 Car Ready");

  delay(1000);
  lcd.clear();
}

// =====================================
// 9. Main Loop
// =====================================
void loop() {
  distanceCM = readDistance();

  // 测量无效时，为安全起见停车
  if (!sensorValid) {
    stopMotors();
    displayStatus(true);
    delay(60);
    return;
  }

  // 小于 10 cm，停止前进
  if (distanceCM < STOP_DISTANCE) {
    stopMotors();
    displayStatus(true);
  }

  // 达到或超过 10 cm，继续前进
  else {
    moveForward();
    displayStatus(false);
  }

  delay(60);
}