#include <LiquidCrystal.h>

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
// 3. 红外传感器
// 白色 = HIGH
// 黑色 = LOW
// =================================================
const int IR_LEFT = 12;
const int IR_RIGHT = 13;

// =================================================
// 4. 速度设置
// =================================================
const int BASE_SPEED = 80;
const int TURN_SPEED = 180;

// 停车后恢复循迹时的直行速度
const int RECOVERY_SPEED = 70;

// 转弯前倒车速度
const int REVERSE_SPEED = 100;

// 转弯前倒车时间
const unsigned long REVERSE_TIME = 50;

// =================================================
// 5. 距离估算参数
// PWM 130 时约 50 cm/s
// 需要根据实际测试校准
// =================================================
const float SPEED_AT_130 = 50.0;

float totalDistance = 0;
unsigned long lastDistanceTime = 0;

// =================================================
// 6. 任务参数
// =================================================
const float CHECKPOINT_DISTANCE = 390.0;
const unsigned long CHECKPOINT_STOP_TIME = 2000;

// =================================================
// 7. 总时间
// =================================================
unsigned long startTime = 0;
unsigned long finishTime = 0;

bool timerFinished = false;

// =================================================
// 8. 状态机
// =================================================
enum RobotState {
  FOLLOW_TO_CHECKPOINT,
  CHECKPOINT_STOP,
  FOLLOW_AFTER_CHECKPOINT,
  FINISHED
};

RobotState state = FOLLOW_TO_CHECKPOINT;

unsigned long stateStartTime = 0;

int currentSpeed = BASE_SPEED;

// =================================================
// 9. 转弯记忆
// 0 = 没有正在执行的转弯
// 1 = 左传感器检测到黑线
// 2 = 右传感器检测到黑线
// =================================================
int preparedTurn = 0;

// =================================================
// 10. 电机控制
// 正数 = 前进
// 负数 = 后退
// =================================================
void setOneMotor(int speed, int en, int inA, int inB) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  }
  else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  }
  else {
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
// 11. 红外传感器
// =================================================
bool leftBlack() {
  return digitalRead(IR_LEFT) == LOW;
}

bool rightBlack() {
  return digitalRead(IR_RIGHT) == LOW;
}

// =================================================
// 12. 转弯前倒车
// 每次新的转弯只执行一次
// =================================================
void reverseBeforeTurn() {

  setMotors(-REVERSE_SPEED, -REVERSE_SPEED);

  delay(REVERSE_TIME);

  stopMotors();
}

// =================================================
// 13. 循迹控制
//
// 左黑右白：倒车50ms，然后按原程序方向转弯
// 左白右黑：倒车50ms，然后按原程序方向转弯
// 两边同色：直行
//
// 返回 true：直行
// 返回 false：转向
// =================================================
bool lineFollowing() {

  bool L = leftBlack();
  bool R = rightBlack();

  // -----------------------------------------------
  // 左传感器检测到黑线
  // -----------------------------------------------
  if (L && !R) {

    // 新的左侧转弯，只倒车一次
    if (preparedTurn != 1) {

      reverseBeforeTurn();

      preparedTurn = 1;
    }

    // 保留原来的电机方向
    setMotors(-TURN_SPEED, TURN_SPEED);

    return false;
  }

  // -----------------------------------------------
  // 右传感器检测到黑线
  // -----------------------------------------------
  else if (!L && R) {

    // 新的右侧转弯，只倒车一次
    if (preparedTurn != 2) {

      reverseBeforeTurn();

      preparedTurn = 2;
    }

    // 保留原来的电机方向
    setMotors(TURN_SPEED, -TURN_SPEED);

    return false;
  }

  // -----------------------------------------------
  // 两边同色
  // -----------------------------------------------
  else {

    // 结束当前转弯记忆
    preparedTurn = 0;

    setMotors(currentSpeed, currentSpeed);

    return true;
  }
}

// =================================================
// 14. 距离计算
// 只计算直行时间
// 原地转向和倒车不计算距离
// =================================================
void updateDistance(bool movingStraight) {

  unsigned long now = millis();

  if (lastDistanceTime == 0) {
    lastDistanceTime = now;
    return;
  }

  float dt = (now - lastDistanceTime) / 1000.0;

  lastDistanceTime = now;

  if (dt <= 0 || dt > 0.2) {
    return;
  }

  if (!movingStraight) {
    return;
  }

  float speedCM =
    SPEED_AT_130 * currentSpeed / 130.0;

  totalDistance += speedCM * dt;
}

// =================================================
// 15. 总时间计算
// =================================================
unsigned long getElapsedTime() {

  if (timerFinished) {
    return finishTime / 1000;
  }

  return (millis() - startTime) / 1000;
}

// =================================================
// 16. LCD 显示
// =================================================
void updateLCD() {

  static unsigned long lastLCDTime = 0;

  if (millis() - lastLCDTime < 250) {
    return;
  }

  lastLCDTime = millis();

  lcd.setCursor(0, 0);

  switch (state) {

    case FOLLOW_TO_CHECKPOINT:
      lcd.print("Follow 390cm    ");
      break;

    case CHECKPOINT_STOP:
      lcd.print("Stop 2 Seconds  ");
      break;

    case FOLLOW_AFTER_CHECKPOINT:
      lcd.print("Final Follow    ");
      break;

    case FINISHED:
      lcd.print("TASK FINISHED   ");
      break;
  }

  unsigned long elapsed = getElapsedTime();

  unsigned long minutes = elapsed / 60;
  unsigned long seconds = elapsed % 60;

  lcd.setCursor(0, 1);

  lcd.print("T:");

  if (minutes < 10) {
    lcd.print("0");
  }

  lcd.print(minutes);
  lcd.print(":");

  if (seconds < 10) {
    lcd.print("0");
  }

  lcd.print(seconds);

  lcd.print(" D:");

  lcd.print((int)(totalDistance + 0.5));

  lcd.print("cm ");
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

  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);

  stopMotors();

  lcd.begin(16, 2);
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Group 39 Ready");

  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  delay(1000);

  totalDistance = 0;

  startTime = millis();
  lastDistanceTime = millis();

  preparedTurn = 0;

  state = FOLLOW_TO_CHECKPOINT;
  stateStartTime = millis();
}

// =================================================
// 18. 主程序
// =================================================
void loop() {

  updateLCD();

  switch (state) {

    // =============================================
    // 第一阶段：循迹行驶390cm
    // =============================================
    case FOLLOW_TO_CHECKPOINT: {

      currentSpeed = BASE_SPEED;

      bool movingStraight = lineFollowing();

      updateDistance(movingStraight);

      if (totalDistance >= CHECKPOINT_DISTANCE) {

        stopMotors();

        preparedTurn = 0;

        state = CHECKPOINT_STOP;
        stateStartTime = millis();

        lastDistanceTime = millis();
      }

      break;
    }

    // =============================================
    // 第二阶段：停车2秒
    // =============================================
    case CHECKPOINT_STOP: {

      stopMotors();

      if (millis() - stateStartTime >= CHECKPOINT_STOP_TIME) {

        state = FOLLOW_AFTER_CHECKPOINT;

        preparedTurn = 0;

        currentSpeed = RECOVERY_SPEED;

        lastDistanceTime = millis();
      }

      break;
    }

    // =============================================
    // 第三阶段：继续循迹
    // 双黑立即停车
    // =============================================
    case FOLLOW_AFTER_CHECKPOINT: {

      bool L = leftBlack();
      bool R = rightBlack();

      // 双黑直接停车
      if (L && R) {

        stopMotors();

        preparedTurn = 0;

        finishTime = millis() - startTime;
        timerFinished = true;

        state = FINISHED;
      }

      else {

        currentSpeed = BASE_SPEED;

        bool movingStraight = lineFollowing();

        updateDistance(movingStraight);
      }

      break;
    }

    // =============================================
    // 第四阶段：任务完成
    // =============================================
    case FINISHED: {

      stopMotors();

      updateLCD();

      break;
    }
  }
}