/*
 * -----------------------------------------------------------------------------
 * 밸런싱 로봇 메인 코드 (Balancing Robot Main Code)
 * -----------------------------------------------------------------------------
 * MCU: ESP32-C3 Super Mini
 * 센서: MPU6050 (가속도/자이로)
 * 모터 드라이버: A4950 (TB6612 칩)
 * 필터: Kalman Filter (제공된 Kalman.h/Kalman.cpp 사용)
 *
 * 기능:
 * - MPU6050 센서 값을 읽어옵니다.
 * - 사용자가 제공한 오프셋 값을 수동으로 적용합니다.
 * - Kalman 필터를 사용하여 Pitch 각도를 계산합니다.
 * - PID 제어를 통해 모터 출력을 계산합니다.
 * - 시리얼 모니터 's' 입력 시 모터 작동 및 디버그 출력 시작
 * - 시리얼 모니터 'x' 입력 시 모터 정지 및 디버그 출력 정지
 * - 초기 부팅 시에는 안내 메시지만 출력하고 대기
 *
 * -----------------------------------------------------------------------------
 * [PlatformIO 참고]
 * 이 코드는 'src/main.cpp'에 위치해야 합니다.
 * 제공된 'Kalman.h'와 'Kalman.cpp' 파일도 'src' 폴더 안에 함께 위치시키거나,
 * 'lib/Kalman' 폴더를 만들어 그 안에 넣고 #include "Kalman.h"를 사용하세요.
 *
 * 필요한 라이브러리 (lib 폴더에 git clone):
 * - ElectronicCats/MPU6050
 * - (Kalman.h/cpp는 이미 제공됨)
 * -----------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <Wire.h>
#include "I2Cdev.h"  // MPU6050 라이브러리의 의존성
#include "MPU6050.h" // ElectronicCats/MPU6050
#include "Kalman.h"  // 사용자 제공 칼만 필터
#include <cmath>     // atan2, sqrt, pow

// --- 핀 정의 (사용자 하드웨어 세팅 기준) ---

// I2C (MPU6050, VL6180X)
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

// 모터 1 (A4950/TB6612 - BIN1, BIN2)
#define PWM1_PIN 10 // BIN1
#define DIR1_PIN 5  // BIN2

// 모터 2 (A4950/TB6612 - AIN1, AIN2)
#define PWM2_PIN 3 // AIN1
#define DIR2_PIN 1 // AIN2

// --- ESP32-C3 PWM 채널 설정 ---
#define PWM1_CHANNEL 0
#define DIR1_CHANNEL 1 
#define PWM2_CHANNEL 2
#define DIR2_CHANNEL 3
const int PWM_FREQ = 5000;    // 모터 PWM 주파수 (Hz)
const int PWM_RESOLUTION = 8; // 8비트 해상도 (0-255)

// --- MPU6050 ---
MPU6050 mpu;
int16_t ax, ay, az, gx, gy, gz; // 원시 데이터

// --- 사용자 설정 오프셋 (제공된 값) ---
// 라이브러리의 setOffset을 사용하지 않고 수동으로 뺌
const int AX_OFFSET = 86;
const int AY_OFFSET = -394;
const int AZ_OFFSET = 552;
const int GX_OFFSET = 641;
const int GY_OFFSET = 1301;
const int GZ_OFFSET = -1365;

// --- 칼만 필터 (Pitch - Y축 회전) ---
// 밸런싱 로봇은 주로 앞뒤 기울기(Pitch)를 사용합니다.
Kalman kalmanY;
float pitch = 0.0; // Y축 회전 (앞/뒤)
float accel_pitch_angle = 0.0;
float gyro_pitch_rate = 0.0;

// --- PID 제어기 ---
// !!! 중요 !!!: Kp, Ki, Kd 값은 로봇의 무게중심, 모터 특성, 배터리 전압에 따라
// 반드시 *튜닝*이 필요합니다. 아래는 임시 시작 값입니다.
double Kp = 21;
double Ki = 3.4;
double Kd = 98;

double setpoint = 0.0; // 목표 각도 (수직)
double error = 0.0;
double lastError = 0.0;
double integral = 0.0;
double derivative = 0.0;
double motorOutput = 0.0; // PID 계산 결과 (모터 속도)

// --- 시간 및 상태 변수 ---
unsigned long lastTime = 0;
float dt = 0.0;             // delta time (초)
bool motorsEnabled = false; // 모터 작동 상태

// --- 함수 프로토타입 ---
void setMotorSpeed(int speed);
void handleSerialCommands();
void seedKalmanFilter();

// =========================================================================
// SETUP
// =========================================================================
void setup()
{
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  } // ESP32-C3 USB CDC 대기

  Serial.println("Balancing Robot LCH JJS... Initializing...");

  // 1. I2C 버스 초기화
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000); // 400kHz I2C

  // 2. MPU6050 초기화
  mpu.initialize();
  if (!mpu.testConnection())
  {
    Serial.println("MPU6050 connection failed! Halting.");
    while (1)
    {
      delay(100);
    }
  }

  // MPU6050 스케일 설정 (Kalman 예제와 일치시키기 위함)
  // 자이로: ±250 dps (LSB/dps = 131.0)
  // 가속도: ±2g (LSB/g = 16384.0)
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu.setDLPFMode(MPU6050_DLPF_BW_5);

  Serial.println("MPU6050 Initialized.");

  // 3. 모터 핀 초기화 (OUTPUT)
  pinMode(PWM1_PIN, OUTPUT);
  pinMode(DIR1_PIN, OUTPUT);
  pinMode(PWM2_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);

  // 4. ESP32-C3 LEDC (PWM) 설정
  ledcSetup(PWM1_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PWM1_PIN, PWM1_CHANNEL);
  ledcSetup(DIR1_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(DIR1_PIN, DIR1_CHANNEL);
  // 모터 2 (AIN1, AIN2)
  ledcSetup(PWM2_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PWM2_PIN, PWM2_CHANNEL);
  ledcSetup(DIR2_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(DIR2_PIN, DIR2_CHANNEL);

  Serial.println("Motor PWM Initialized.");

  // 5. 칼만 필터 초기값 설정 (시드)
  // (이 함수는 이제 시리얼 출력을 하지 않습니다)
  seedKalmanFilter();

  // *** 요청하신 출력 부분 ***
  Serial.println("Kalman Filter Seeded.");
  Serial.println("Setup complete. Send 's' to start motors, 'x' to stop.");

  // 6. 타이머 시작
  lastTime = micros();
}

// =========================================================================
// LOOP
// =========================================================================
void loop()
{
  // 1. 시리얼 명령 확인
  handleSerialCommands();

  // 2. Delta Time (dt) 계산 (단위: 초)
  unsigned long now = micros();
  dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  // 3. MPU6050 원시 데이터 읽기
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // 4. 사용자 오프셋 수동 적용 (요청 사항)
  // (참고: MPU6050 라이브러리의 오프셋 기능 사용 안 함)
  int16_t ax_cal = ax - AX_OFFSET;
  int16_t ay_cal = ay - AY_OFFSET;
  int16_t az_cal = az - AZ_OFFSET;
  int16_t gy_cal = gy - GY_OFFSET;
  // gx, gz는 밸런싱(Pitch)에 직접 사용되진 않지만, 계산해 둠.
  // int16_t gx_cal = gx - GX_OFFSET;
  // int16_t gz_cal = gz - GZ_OFFSET;

  // 5. 각도 및 각속도 계산

  // 5-1. 가속도계 기반 Pitch 각도 계산 (Y축 회전)
  // ComplementaryFilter_LCD.cpp의 계산식 참조
  // atan2(-ax, sqrt(ay^2 + az^2))
  accel_pitch_angle = atan2(-ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);

  // 5-2. 자이로 기반 Pitch 각속도 (Y축 회전)
  // FS_250 (±250 dps) 스케일이므로 131.0 LSB/dps로 나눔
  gyro_pitch_rate = gy_cal / 131.0;

  // 6. 칼만 필터 업데이트
  // getAngle(가속도각도, 자이로각속도, dt)
  pitch = kalmanY.getAngle(accel_pitch_angle, gyro_pitch_rate, dt);

  // 7. PID 제어 계산
  error = setpoint - pitch; // 목표 각도(0도)와 현재 각도의 차이

  // 적분항 (I) - 누적 오차 (바람 등 지속적인 외란 보상)
  integral += error * dt;
  // 적분 와인드업 방지 (옵션이지만 권장)
  integral = constrain(integral, -100, 100);

  // 미분항 (D) - 오차의 변화율 (급격한 변화에 대응)
  derivative = (error - lastError) / dt;
  // derivative = gyro_pitch_rate;

  // 최종 PID 출력
  motorOutput = (Kp * error) + (Ki * integral) + (Kd * derivative);

  // 다음 계산을 위해 현재 오차 저장
  lastError = error;

  // 8. 모터 출력 적용
  if (motorsEnabled)
  {
    // PID 출력을 모터 속도로 변환
    // PWM 해상도가 8비트(0-255)이므로 출력값을 제한
    int motorSpeed = constrain(motorOutput, -255, 255);
    setMotorSpeed(motorSpeed);
  }
  else
  {
    // 'x'가 입력되면 모터 정지
    setMotorSpeed(0);
    // 모터가 꺼지면 PID 항 리셋 (다시 켤 때 튀는 현상 방지)
    integral = 0;
    lastError = 0;
  }

  // 9. (디버깅) 시리얼 출력
  // 's'를 눌러 motorsEnabled가 true일 때만 출력됩니다.
  // 'x'를 누르면 motorsEnabled가 false가 되어 이 블록은 실행되지 않습니다.
  if (motorsEnabled)
  {
    Serial.print("Pitch: ");
    Serial.print(pitch);
    Serial.print("\t AccelPitch: ");
    Serial.print(accel_pitch_angle);
    Serial.print("\t GyroRate: ");
    Serial.print(gyro_pitch_rate);
    Serial.print("\t MotorOut: ");
    Serial.println(motorOutput);
  }
}

// =========================================================================
// HELPER FUNCTIONS
// =========================================================================

/**
 * @brief 모터 속도 및 방향 제어
 * @param speed -255 (후진) ~ +255 (전진)
 */
void setMotorSpeed(int speed)
{
  int pwmValue = constrain(abs(speed), 0, 255);

  // speed > 0: PID가 "앞으로 가라" (Forward) 명령
  // 님의 배선(IN1=PWM, IN2=DIR) 기준 Forward는 (IN1=PWM, IN2=LOW) 입니다.
  if (speed > 0)
  { // 정회전 (Forward)
    // 모터 1 (BIN1=PWM, BIN2=LOW)
    ledcWrite(PWM1_CHANNEL, 0);
    ledcWrite(DIR1_CHANNEL, pwmValue);
    // 모터 2 (AIN1=PWM, AIN2=LOW)
    ledcWrite(PWM2_CHANNEL, 0);
    ledcWrite(DIR2_CHANNEL, pwmValue);

    // speed < 0: PID가 "뒤로 가라" (Backward) 명령
    // 님의 배선(IN1=PWM, IN2=DIR) 기준 Backward는 (IN1=LOW, IN2=PWM) 입니다.
  }
  else if (speed < 0)
  { // 역회전 (Backward)
    // 모터 1 (BIN1=LOW, BIN2=PWM)
    ledcWrite(PWM1_CHANNEL, pwmValue);
    ledcWrite(DIR1_CHANNEL, 0);
    // 모터 2 (AIN1=LOW, AIN2=PWM)
    ledcWrite(PWM2_CHANNEL, pwmValue);
    ledcWrite(DIR2_CHANNEL, 0);
  }
  else
  { // 정지 (Brake)
    // (IN1=LOW, IN2=LOW) 또는 (IN1=HIGH, IN2=HIGH) 둘 다 브레이크입니다.
    // LOW가 더 안전합니다.
    ledcWrite(PWM1_CHANNEL, 0);
    ledcWrite(DIR1_CHANNEL, 0);
    ledcWrite(PWM2_CHANNEL, 0);
    ledcWrite(DIR2_CHANNEL, 0);
  }
}

/**
 * @brief 시리얼 입력 처리 ('s' = 시작, 'x' = 정지)
 */
void handleSerialCommands()
{
  if (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == 's' || c == 'S')
    {
      if (!motorsEnabled)
      { // 모터가 꺼져있을 때만 메시지 출력
        motorsEnabled = true;
        Serial.println("Motors Enabled. Debug output started.");
      }
    }
    else if (c == 'x' || c == 'X')
    {
      if (motorsEnabled)
      { // 모터가 켜져있을 때만 메시지 출력
        motorsEnabled = false;
        Serial.println("Motors Disabled. Debug output stopped.");
      }
    }
  }
}

/**
 * @brief setup()에서 호출. MPU6050의 초기 각도를 읽어 칼만 필터에 설정.
 * (요청에 따라 시리얼 출력을 제거함)
 */
void seedKalmanFilter()
{
  delay(100); // 센서 안정화 대기

  // 여러 번 읽어서 평균을 내는 것이 더 정확하지만, 여기서는 1회만 읽음
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  int16_t ax_cal = ax - AX_OFFSET;
  int16_t ay_cal = ay - AY_OFFSET;
  int16_t az_cal = az - AZ_OFFSET;

  float initial_pitch = atan2(-ax_cal, sqrt(pow(ay_cal, 2) + pow(az_cal, 2))) * (180.0 / M_PI);

  kalmanY.setAngle(initial_pitch);
}