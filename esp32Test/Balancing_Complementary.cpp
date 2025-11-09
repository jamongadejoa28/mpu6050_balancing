#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <cmath>

// --- 핀 정의 ---
#define MPU_SDA 8
#define MPU_SCL 9
#define MOTOR1_PWM 3
#define MOTOR1_DIR 1
#define MOTOR2_PWM 10
#define MOTOR2_DIR 5

// --- MPU6050 객체 ---
MPU6050 mpu;
int16_t ax, ay, az;
int16_t gx, gy, gz;

// --- 오프셋 ---
const int AX_OFFSET = 86;
const int AY_OFFSET = -394;
const int AZ_OFFSET = 552;
const int GX_OFFSET = 641;
const int GY_OFFSET = 1301;
const int GZ_OFFSET = -1365;

// --- 상보 필터 ---
float complementaryAngle = 0.0;
float alpha = 0.98;

// --- PID 제어 변수 ---
// [!!! 튜닝 시작점 !!!]
// 1. Kp부터 튜닝 시작 (Ki=0, Kd=0)
// 2. Kp 튜닝 후 Kd 튜닝
// 3. 마지막에 Ki 튜닝
float Kp = 3.85;   // [튜닝 필요] (예: 1, 2, 4, 6, 8... 순서로 테스트)
float Ki = 0.0; // [필수] P와 D가 안정화될 때까지 0.0으로 고정
float Kd = 1; // [튜닝 필요] (P 튜닝이 끝난 후 0.1, 0.2, 0.4... 순서로 테스트)

float setpoint = 0.0; // [튜닝 필요] (P, D 튜닝 후 0.1, -0.1 식으로 테스트)
float integral = 0.0;
// prevError는 더 이상 필요하지 않습니다.

// --- 시간 변수 ---
unsigned long lastTime;
float dt;
unsigned long lastDebugPrintTime = 0;
const long debugPrintInterval = 100;

// --- 모터 PWM 설정 ---
const int pwmFreq = 5000;
const int pwmRes = 8;
const int LEDC_CHAN_M1_A = 0;
const int LEDC_CHAN_M1_B = 1;
const int LEDC_CHAN_M2_A = 2;
const int LEDC_CHAN_M2_B = 3;

bool balancingEnabled = false;

/**
 * @brief PID 제어기 (D항 안정화 버전)
 * [!!! 중요: 함수 매개변수가 변경되었습니다 !!!]
 * @param currentAngle 현재 각도 (P제어용)
 * @param gyroRate     현재 각속도 (D제어용)
 */
float pidControl(float currentAngle, float gyroRate)
{
  float error = setpoint - currentAngle;

  // --- P (Proportional) ---
  float pOut = Kp * error;

  // --- I (Integral) ---
  // (Ki가 0이므로 현재 iOut은 0이 됩니다)
  integral += error * dt;
  integral = constrain(integral, -100.0, 100.0); // 안티 와인드업
  float iOut = Ki * integral;

  // --- D (Derivative) ---
  // [핵심 수정] 불안정한 (error-prevError)/dt 대신,
  // 안정적인 실제 각속도(gyroRate)를 직접 사용합니다.
  float dOut = Kd * gyroRate;

  // --- 총 출력 ---
  float output = pOut + iOut + dOut;

  output = constrain(output, -255, 255);

  return output;
}

// New Motor Deadzone instance
const int MOTOR_DEADZONE = 100;

// setMotorSpeed 함수는 변경 없음 (기존 코드와 동일)
void setMotorSpeed(float m1Speed, float m2Speed)
{
  int m1Pwm, m2Pwm;

  // --- 모터 1 PWM 계산 ---
  if (abs(m1Speed) < 0.1)
  {
    m1Pwm = 0;
  }
  else
  {
    // PID 출력(1 ~ 255)을 -> 모터 최소 구동값(DEADZONE ~ 255)으로 매핑합니다.
    m1Pwm = (int)((abs(m1Speed) - 0.1) * (255.0 - MOTOR_DEADZONE) / (255.0 - 0.1) + MOTOR_DEADZONE);
  }
  m1Pwm = constrain(m1Pwm, 0, 255); // (안전장치)

  // --- 모터 2 PWM 계산 ---
  if (abs(m2Speed) < 0.1)
  {
    m2Pwm = 0;
  }
  else
  {
    m2Pwm = (int)((abs(m2Speed) - 0.1) * (255.0 - MOTOR_DEADZONE) / (255.0 - 0.1) + MOTOR_DEADZONE);
  }
  m2Pwm = constrain(m2Pwm, 0, 255); // (안전장치)

  // --- 방향 제어 (기존과 동일) ---
  // 모터 1 (AIN1 = M1_A, AIN2 = M1_B)
  if (m1Speed > 0)
  { // 정방향
    ledcWrite(LEDC_CHAN_M1_A, m1Pwm);
    ledcWrite(LEDC_CHAN_M1_B, 0);
  }
  else if (m1Speed < 0)
  { // 역방향
    ledcWrite(LEDC_CHAN_M1_A, 0);
    ledcWrite(LEDC_CHAN_M1_B, m1Pwm);
  }
  else
  { // 정지
    ledcWrite(LEDC_CHAN_M1_A, 0);
    ledcWrite(LEDC_CHAN_M1_B, 0);
  }

  // 모터 2 (BIN1 = M2_A, BIN2 = M2_B)
  if (m2Speed > 0)
  { // 정방향
    ledcWrite(LEDC_CHAN_M2_A, m2Pwm);
    ledcWrite(LEDC_CHAN_M2_B, 0);
  }
  else if (m2Speed < 0)
  { // 역방향
    ledcWrite(LEDC_CHAN_M2_A, 0);
    ledcWrite(LEDC_CHAN_M2_B, m2Pwm);
  }
  else
  { // 정지
    ledcWrite(LEDC_CHAN_M2_A, 0);
    ledcWrite(LEDC_CHAN_M2_B, 0);
  }
}

// setup 함수는 변경 없음 (기존 코드와 동일)
void setup()
{
  delay(300);
  Serial.begin(115200);
  delay(100);

  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(400000);
  Serial.println("I2C bus initialized.");

  mpu.initialize();
  if (!mpu.testConnection())
  {
    Serial.println("MPU6050 connection failed!");
    while (1)
      ;
  }
  Serial.println("MPU6050 connection successful!");
  mpu.setDLPFMode(MPU6050_DLPF_BW_5);
  Serial.println("Using manual offsets in loop.");

  ledcSetup(LEDC_CHAN_M1_A, pwmFreq, pwmRes);
  ledcAttachPin(MOTOR1_PWM, LEDC_CHAN_M1_A);
  ledcSetup(LEDC_CHAN_M1_B, pwmFreq, pwmRes);
  ledcAttachPin(MOTOR1_DIR, LEDC_CHAN_M1_B);
  ledcSetup(LEDC_CHAN_M2_A, pwmFreq, pwmRes);
  ledcAttachPin(MOTOR2_PWM, LEDC_CHAN_M2_A);
  ledcSetup(LEDC_CHAN_M2_B, pwmFreq, pwmRes);
  ledcAttachPin(MOTOR2_DIR, LEDC_CHAN_M2_B);

  setMotorSpeed(0, 0);
  lastTime = micros();
  Serial.println("Press 's' to start balancing, 'x' to stop.");
}

void loop()
{
  // 시리얼 입력 처리 (기존과 동일)
  if (Serial.available() > 0)
  {
    char cmd = Serial.read();
    if (cmd == 's' || cmd == 'S')
    {
      Serial.println("Balancing Start!");
      integral = 0.0; // [중요] I-term 리셋
      // prevError = 0.0; // 더 이상 필요 없음
      complementaryAngle = 0.0; // [추가] 각도도 리셋
      balancingEnabled = true;
    }
    else if (cmd == 'x' || cmd == 'X')
    {
      Serial.println("Balancing STOP!");
      setMotorSpeed(0, 0);
      balancingEnabled = false;
    }
  }

  if (!balancingEnabled)
  {
    delay(10);
    return;
  }

  // --- 1. 시간(dt) 계산 ---
  unsigned long now = micros();
  dt = (float)(now - lastTime) / 1000000.0;
  lastTime = now;

  // --- 2. 센서 값 읽기 ---
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // --- 3. 오프셋 및 계산 ---
  long ax_cal = ax - AX_OFFSET;
  long ay_cal = ay - AY_OFFSET;
  long az_cal = az - AZ_OFFSET;
  long gy_cal = gy - GY_OFFSET;

  float accelAngle = atan2(ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);
  float gyroRate_deg_s = gy_cal / 131.0;

  // --- 4. 상보 필터 ---
  complementaryAngle = alpha * (complementaryAngle + gyroRate_deg_s * dt) + (1.0 - alpha) * (accelAngle);
  float balancedAngle = complementaryAngle;

  // --- 5. PID 제어 ---
  // [!!! 핵심 수정 !!!]
  // pidControl에 (각도)와 (각속도)를 모두 전달합니다.
  float pidOutput = pidControl(balancedAngle, gyroRate_deg_s);

  // --- 6. 모터 제어 ---
  // int motorSpeed = (int)pidOutput;

  // [방향 유지] 사용자님의 관찰이 맞으므로, 방향을 뒤집지 않습니다.
  setMotorSpeed(pidOutput, pidOutput);

  // --- 7. 디버그 출력 (기존과 동일) ---
  unsigned long currentMillis = millis();
  if (currentMillis - lastDebugPrintTime >= debugPrintInterval)
  {
    lastDebugPrintTime = currentMillis;
    Serial.print("Accel Angle: ");
    Serial.print(accelAngle);
    Serial.print("\t Gyro Rate: ");
    Serial.print(gyroRate_deg_s);
    Serial.print("\t Comp Angle: ");
    Serial.print(balancedAngle);
    Serial.print("\t PID Output: ");
    Serial.print(pidOutput);
    Serial.print("\t Motor Speed: ");
    Serial.println(pidOutput);
  }
}