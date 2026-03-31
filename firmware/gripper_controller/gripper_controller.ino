#include <Servo.h>

// ===================== 伺服 & I/O =====================
Servo myservo;

const int SERVO_PIN = 9;

// ===================== 1) 角度 <-> gap 模型 =====================
// gap(mm) = 70 * sin((90° - angle°) * PI / 180) - GAP_OFFSET

const float GAP_OFFSET = 13.1f;

// 馬達角度偏移值: motor_angle = logical_angle + MOTOR_OFFSET
const float MOTOR_OFFSET = 2.44f;

// 角度範圍（機構限制，邏輯角度）
const int openAngle      = 45;  // 最開（gap 最大）
const int closedAngleMax = 80;  // 閉合最大限制

static inline float gapFromAngle(float angleDeg) {
  float radians = (90.0f - angleDeg) * PI / 180.0f;
  return 70.0f * sin(radians) - GAP_OFFSET;
}

static inline float angleFromGap(float gapMm) {
  float sinVal = (gapMm + GAP_OFFSET) / 70.0f;
  sinVal = constrain(sinVal, -1.0f, 1.0f);
  return 90.0f - asin(sinVal) * 180.0f / PI;
}

// 可達 gap 範圍
const float GAP_MAX = 70.0f * sin((90.0f - openAngle) * PI / 180.0f) - GAP_OFFSET;
const float GAP_MIN = 70.0f * sin((90.0f - closedAngleMax) * PI / 180.0f) - GAP_OFFSET;

static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}
static inline float clampGap(float g)   { return clampf(g, GAP_MIN, GAP_MAX); }
static inline float clampAngle(float a) { return clampf(a, (float)openAngle, (float)closedAngleMax); }

// ===================== 2) 力模型 F = 117.07(h-g) + 27.953 =====================
const float K_FORCE = 117.07f;
const float C_FORCE = 27.953f;

static inline float gapFromHAndForce(float h_mm, float F_g) {
  float x = (F_g - C_FORCE) / K_FORCE;
  return h_mm - x;
}

// ===================== 3) A4 書本：厚度 -> 夾取力 =====================
const float WEIGHT_PER_MM   = 80.0f;
const float GRIP_FORCE_GAIN = 1.8f;
const float GRIP_FORCE_MIN  = 150.0f;
const float GRIP_FORCE_MAX  = 1800.0f;

static inline float autoForceFromThickness(float h_mm) {
  float F = WEIGHT_PER_MM * h_mm * GRIP_FORCE_GAIN;
  return clampf(F, GRIP_FORCE_MIN, GRIP_FORCE_MAX);
}

// ===================== 當前狀態 =====================
float currentAngle = openAngle;
float currentGap;

float bookThickness = 25.0f;

// ===================== 動作函式 =====================

void moveToAngle(float angle) {
  angle = clampAngle(angle);
  myservo.write((int)(angle + MOTOR_OFFSET + 0.5f));
  currentAngle = angle;
  currentGap   = gapFromAngle(angle);

  // [GAP_OK] prefix is required by the Python GripperController
  Serial.print(F("[GAP_OK] A="));
  Serial.print(currentAngle, 2);
  Serial.print(F(" G="));
  Serial.println(currentGap, 2);
}

void moveToGap(float gap) {
  gap = clampGap(gap);
  float angle = clampAngle(angleFromGap(gap));
  myservo.write((int)(angle + MOTOR_OFFSET + 0.5f));
  currentAngle = angle;
  currentGap   = gapFromAngle(angle);

  // [GAP_OK] prefix is required by the Python GripperController
  Serial.print(F("[GAP_OK] A="));
  Serial.print(currentAngle, 2);
  Serial.print(F(" G="));
  Serial.println(currentGap, 2);
}

void openGripper() {
  moveToAngle(openAngle);
}

void gripWithForce(float h_mm) {
  // Stage 1: 接觸
  float g1 = clampGap(h_mm);
  float a1 = clampAngle(angleFromGap(g1));
  myservo.write((int)(a1 + MOTOR_OFFSET + 0.5f));
  Serial.print(F("STAGE1 A="));
  Serial.print(a1, 2);
  Serial.print(F(" G="));
  Serial.println(g1, 2);
  delay(500);

  // Stage 2: 施力
  float F_target = autoForceFromThickness(h_mm);
  float g2 = clampGap(gapFromHAndForce(h_mm, F_target));
  moveToAngle(clampAngle(angleFromGap(g2)));  // 會輸出 [GAP_OK]
  Serial.print(F("F="));
  Serial.println(F_target, 1);
}

void printStatus() {
  Serial.println(F("===== 夾爪狀態 ====="));
  Serial.print(F("角度 (deg): "));    Serial.println(currentAngle, 2);
  Serial.print(F("gap  (mm):  "));    Serial.println(currentGap, 2);
  Serial.print(F("書本厚度(mm): "));  Serial.println(bookThickness, 2);
  Serial.print(F("gap 範圍 (mm): [")); Serial.print(GAP_MIN, 2);
  Serial.print(F(", "));              Serial.print(GAP_MAX, 2);
  Serial.println(F("]"));
  Serial.println(F("===================="));
}

void printHelp() {
  Serial.println(F("===== 夾爪指令 ====="));
  Serial.println(F("G <mm>   移動到指定 gap"));
  Serial.println(F("A <deg>  移動到指定角度"));
  Serial.println(F("O        完全打開"));
  Serial.println(F("H <mm>   設定書本厚度並執行兩段式夾取"));
  Serial.println(F("S        查詢當前狀態"));
  Serial.println(F("?        顯示說明"));
  Serial.println(F("===================="));
}

// ===================== Serial 指令解析 =====================

void processCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  char cmd = toupper(line[0]);
  String arg = "";
  if (line.length() >= 2) {
    arg = line.substring(1);
    arg.trim();
  }

  switch (cmd) {
    case 'G':
      if (arg.length() > 0) moveToGap(arg.toFloat());
      else Serial.println(F("ERR 格式：G <mm>"));
      break;

    case 'A':
      if (arg.length() > 0) moveToAngle(arg.toFloat());
      else Serial.println(F("ERR 格式：A <deg>"));
      break;

    case 'O':
      openGripper();
      break;

    case 'H':
      if (arg.length() > 0) {
        bookThickness = arg.toFloat();
        gripWithForce(bookThickness);
      } else {
        Serial.println(F("ERR 格式：H <mm>"));
      }
      break;

    case 'S':
      printStatus();
      break;

    case '?':
      printHelp();
      break;

    default:
      Serial.print(F("ERR 未知指令："));
      Serial.println(line);
      break;
  }
}

void readSerialCommands() {
  static String line = "";
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      processCommand(line);
      line = "";
    } else {
      if (line.length() < 64) line += c;
    }
  }
}

// ===================== setup / loop =====================

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  myservo.attach(SERVO_PIN);

  currentGap = gapFromAngle(openAngle);
  myservo.write((int)(openAngle + MOTOR_OFFSET + 0.5f));
  currentAngle = openAngle;

  Serial.println(F("=== 夾爪控制器啟動 ==="));
  printHelp();
  Serial.print(F("初始狀態：OPEN A="));
  Serial.print(currentAngle, 2);
  Serial.print(F(" G="));
  Serial.println(currentGap, 2);
}

void loop() {
  readSerialCommands();
}
